#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <camera/photography_settings.h>
#include <stream/stream_delegate.h>

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include "panorama_cuda.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

namespace {
using Image = sensor_msgs::msg::CompressedImage;
using Steady = std::chrono::steady_clock;

struct GstUnref {
    void operator()(GstElement* object) const { gst_object_unref(object); }
    void operator()(GstBus* object) const { gst_object_unref(object); }
    void operator()(GstSample* object) const { gst_sample_unref(object); }
    void operator()(GstMessage* object) const { gst_message_unref(object); }
};
template <class T> using GstPtr = std::unique_ptr<T, GstUnref>;

// USB delivers one compressed access unit per callback. Preserve the G1
// ingress time through NVDEC and NVJPEG without mapping the camera clock.
class Preview : public ins_camera::StreamDelegate {
public:
    Preview(const std::string& codec, rclcpp::Clock::SharedPtr clock) : clock_(std::move(clock)) {
        const std::string pipeline =
            "appsrc name=usb is-live=true format=time caps=video/x-" + codec +
            ",stream-format=byte-stream,alignment=au ! " + codec +
            "parse ! nvv4l2decoder drop-frame-interval=5 ! nvvidconv name=scale ! "
            "video/x-raw(memory:NVMM),format=I420,width=" + std::to_string(PanoramaCuda::width) +
            ",height=" + std::to_string(PanoramaCuda::height) + " ! "
            "nvjpegenc quality=85 ! appsink name=jpeg sync=false max-buffers=1 drop=true";
        GError* error = nullptr;
        pipe_.reset(gst_parse_launch(pipeline.c_str(), &error));
        if (error) {
            std::string message(error->message);
            g_error_free(error);
            throw std::runtime_error(message);
        }
        src_.reset(gst_bin_get_by_name(GST_BIN(pipe_.get()), "usb"));
        sink_.reset(gst_bin_get_by_name(GST_BIN(pipe_.get()), "jpeg"));
        bus_.reset(gst_element_get_bus(pipe_.get()));
        GstPtr<GstElement> scale(gst_bin_get_by_name(GST_BIN(pipe_.get()), "scale"));
        auto* pad = gst_element_get_static_pad(scale.get(), "sink");
        gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, select_output, this, nullptr);
        gst_object_unref(pad);
        pad = gst_element_get_static_pad(scale.get(), "src");
        gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, project, this, nullptr);
        gst_object_unref(pad);
        if (gst_element_set_state(pipe_.get(), GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE)
            throw std::runtime_error("Jetson preview pipeline could not enter PLAYING");
    }

    void stop() { gst_element_set_state(pipe_.get(), GST_STATE_NULL); }
    void set_video_output(bool enabled) { video_output_ = enabled; }
    void OnAudioData(const uint8_t*, size_t, int64_t) override {}
    void OnGyroData(const std::vector<ins_camera::GyroData>& packet) override {
        if (orientation_ready_) return;
        std::lock_guard<std::mutex> lock(gyro_mutex_);
        for (const auto& g : packet) {
            const double norm = std::sqrt(g.ax*g.ax + g.ay*g.ay + g.az*g.az);
            if (!(norm >= 0.8 && norm <= 1.2)) {
                sum_ = {};
                n_samples_ = 0;
                continue;
            }
            const std::array<double, 3> v{{g.ax/norm, g.ay/norm, g.az/norm}};
            if (n_samples_ && (sum_[0]*v[0] + sum_[1]*v[1] + sum_[2]*v[2]) < 0.98*n_samples_) {
                sum_ = {};
                n_samples_ = 0;
            }
            if (!n_samples_) sample_start_ = Steady::now();
            for (size_t axis = 0; axis < 3; ++axis) sum_[axis] += v[axis];
            ++n_samples_;
        }
        if (n_samples_ >= 32 && Steady::now() - sample_start_ >= std::chrono::milliseconds(160)) {
            orientation_ready_ = true;
            gyro_ready_.notify_one();
        }
    }
    std::array<double, 3> level(PanoramaCalibration calibration) {
        std::array<double, 3> imu;
        {
            std::unique_lock<std::mutex> lock(gyro_mutex_);
            if (!gyro_ready_.wait_for(lock, std::chrono::seconds(6), [this] { return orientation_ready_.load(); }))
                throw std::runtime_error("no stable startup gravity sample from Insta360 IMU");
            const double length = std::sqrt(sum_[0]*sum_[0] + sum_[1]*sum_[1] + sum_[2]*sum_[2]);
            for (size_t i = 0; i < 3; ++i) imu[i] = sum_[i]/length;
        }
        calibration.camera_down = {{imu[0], imu[2], -imu[1]}};
        panorama_.reset(new PanoramaCuda(calibration));
        map_ready_ = true;
        return imu;
    }
    void OnExposureData(const ins_camera::ExposureData&) override {}

    void OnVideoData(const uint8_t* data, size_t bytes, int64_t, uint8_t, int stream) override {
        if (stream != 0 || bytes == 0 || failed_) return;
        constexpr guint64 max_backlog = 4 * 1024 * 1024;
        auto* src = GST_APP_SRC(src_.get());
        if (gst_app_src_get_current_level_bytes(src) + bytes > max_backlog) {
            failed_ = true;
            return;
        }
        auto* buf = gst_buffer_new_allocate(nullptr, bytes, nullptr);
        GST_BUFFER_PTS(buf) = clock_->now().nanoseconds();
        gst_buffer_fill(buf, 0, data, bytes);
        if (gst_app_src_push_buffer(src, buf) != GST_FLOW_OK) failed_ = true;
    }

    bool receive(Image& image) {
        if (failed_) throw std::runtime_error("SDK preview pipeline is not accepting frames");
        GstPtr<GstMessage> error(gst_bus_pop_filtered(bus_.get(), GST_MESSAGE_ERROR));
        if (error) {
            GError* detail = nullptr;
            gst_message_parse_error(error.get(), &detail, nullptr);
            std::string why(detail->message);
            g_error_free(detail);
            throw std::runtime_error(why);
        }
        GstPtr<GstSample> sample(gst_app_sink_try_pull_sample(GST_APP_SINK(sink_.get()), 100 * GST_MSECOND));
        if (!sample) return false;
        auto* buf = gst_sample_get_buffer(sample.get());
        if (!GST_BUFFER_PTS_IS_VALID(buf)) throw std::runtime_error("decoded image lost its G1 ingress stamp");
        image.header.stamp = rclcpp::Time(static_cast<int64_t>(GST_BUFFER_PTS(buf)));
        image.header.frame_id = "insta360_panorama_optical";
        image.format = "jpeg";
        image.data.resize(gst_buffer_get_size(buf));
        gst_buffer_extract(buf, 0, image.data.data(), image.data.size());
        return true;
    }

private:
    static GstPadProbeReturn project(GstPad*, GstPadProbeInfo* info, gpointer data) {
        auto& self = *static_cast<Preview*>(data);
        if (!self.map_ready_) return GST_PAD_PROBE_DROP;
        try {
            self.panorama_->render(GST_PAD_PROBE_INFO_BUFFER(info));
            return GST_PAD_PROBE_OK;
        } catch (const std::exception& e) {
            GST_ELEMENT_ERROR(self.pipe_.get(), STREAM, FAILED, ("%s", e.what()), (nullptr));
            return GST_PAD_PROBE_DROP;
        }
    }
    // NVDEC keeps consuming the predictive bitstream. Skip decoded surfaces
    // before VIC and NVJPEG when only the low-rate image output is requested.
    static GstPadProbeReturn select_output(GstPad*, GstPadProbeInfo*, gpointer data) {
        auto& self = *static_cast<Preview*>(data);
        auto now = Steady::now();
        if (!self.video_output_ && now < self.next_image_) return GST_PAD_PROBE_DROP;
        self.next_image_ = now + std::chrono::seconds(1);
        return GST_PAD_PROBE_OK;
    }
    rclcpp::Clock::SharedPtr clock_;
    std::unique_ptr<PanoramaCuda> panorama_;
    std::mutex gyro_mutex_;
    std::condition_variable gyro_ready_;
    std::array<double, 3> sum_{};
    size_t n_samples_ = 0;
    Steady::time_point sample_start_;
    std::atomic<bool> orientation_ready_{false}, map_ready_{false};
    GstPtr<GstElement> pipe_, src_, sink_;
    GstPtr<GstBus> bus_;
    std::atomic<bool> failed_{false};
    std::atomic<bool> video_output_{false};
    Steady::time_point next_image_{};
};

class Camera {
public:
    Camera() {
        ins_camera::DeviceDiscovery discovery;
        auto devices = discovery.GetAvailableDevices();
        auto it = std::find_if(devices.begin(), devices.end(), [](const auto& d) {
            return d.info.connection_type == ins_camera::ConnectionType::USB &&
                   d.camera_type == ins_camera::CameraType::Insta360X4Air;
        });
        if (it != devices.end()) camera_ = std::make_shared<ins_camera::Camera>(it->info);
        const bool open = camera_ && camera_->Open();
        discovery.FreeDeviceDescriptors(devices);
        if (!open) throw std::runtime_error("Insta360 X4 Air SDK USB device unavailable; check USB mode and plugdev access");
    }
    ~Camera() {
        if (streaming_) camera_->StopLiveStreaming();
        camera_->Close();
    }
    ins_camera::PreviewParam params() const { return camera_->GetPreviewParam(); }
    void start(const std::shared_ptr<Preview>& preview) {
        std::shared_ptr<ins_camera::StreamDelegate> delegate = preview;
        camera_->SetStreamDelegate(delegate);
        ins_camera::LiveStreamParam params{};
        params.enable_audio = false;
        params.enable_gyro = true;
        params.using_lrv = false;
        params.video_resolution = ins_camera::VideoResolution::RES_1920_960P30;
        params.lrv_video_resulution = params.video_resolution;
        params.video_bitrate = 4 * 1024 * 1024;
        streaming_ = camera_->StartLiveStreaming(params);
        if (!streaming_) throw std::runtime_error("Insta360 SDK rejected live preview");
    }
private:
    std::shared_ptr<ins_camera::Camera> camera_;
    bool streaming_ = false;
};
}  // namespace

int main(int argc, char** argv) {
    gst_init(nullptr, nullptr);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("insta360_capture");
    auto pub = node->create_publisher<Image>("/sensors/insta360/preview/compressed", rclcpp::SensorDataQoS().keep_last(1));
    int exit_status = 0;
    std::shared_ptr<Preview> preview;
    try {
        ins_camera::SetLogLevel(ins_camera::LogLevel::ERR);
        Camera camera;
        auto params = camera.params();
        const std::string codec = params.encode_type == ins_camera::VideoEncodeType::H265 ? "h265" : "h264";
        if (params.GetCalibrationCount() < 3) throw std::runtime_error("camera did not return its V3 lens calibration");
        PanoramaCalibration calibration{params.GetCalibration(2), static_cast<int>(params.GetCropSrcWidth()),
            static_cast<int>(params.GetCropSrcHeight()), static_cast<int>(params.GetCropDstWidth()),
            static_cast<int>(params.GetCropDstHeight()), params.GetCropOffsetX(), params.GetCropOffsetY()};
        preview = std::make_shared<Preview>(codec, node->get_clock());
        camera.start(preview);
        auto gravity = preview->level(calibration);
        RCLCPP_INFO(node->get_logger(), "Panorama level set from startup gravity [%.4f, %.4f, %.4f]",
                    gravity[0], gravity[1], gravity[2]);
        RCLCPP_INFO(node->get_logger(), "Insta360 X4 Air USB %s -> NVDEC/VIC/CUDA/NVJPEG, %dx%d equirectangular panorama",
                    codec.c_str(), PanoramaCuda::width, PanoramaCuda::height);
        auto last = Steady::now();
        auto check_mode = Steady::time_point{};
        while (rclcpp::ok()) {
            auto now = Steady::now();
            if (now >= check_mode) {
                preview->set_video_output(node->count_publishers("/sensors/insta360/video/compressed") > 0);
                check_mode = now + std::chrono::milliseconds(150);
            }
            Image image;
            if (preview->receive(image)) {
                pub->publish(image);
                last = Steady::now();
            } else if (Steady::now() - last > std::chrono::seconds(8)) {
                throw std::runtime_error("no decoded Insta360 preview frame for 8 seconds");
            }
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "%s", e.what());
        exit_status = 1;
    }
    if (preview) preview->stop();
    if (rclcpp::ok()) rclcpp::shutdown();
    return exit_status;
}
