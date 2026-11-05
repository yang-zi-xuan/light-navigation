// 穿洞区间检测的实现。
// initialize 把灰度掩码图二值化并标记连通域，其中黑色像素表示穿洞区域。computeIntervals
// 沿轨迹按固定时间步长采样，逐像素查表得到轨迹进入和离开黑色区域的时刻，
// 过滤过短的片段后，按前后扩展时间生成穿洞生效时间区间，并合并相邻区间。
// 区间随 MincoTrajectory 消息的 cross_hole_* 字段发布。
#include "gcopter/cross_hole_checker.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
// 把 value 限制在 [lower, upper] 内。
double clampDouble(const double value, const double lower, const double upper)
{
    return std::max(lower, std::min(value, upper));
}
}

// 加载并预处理穿洞掩码图，成功后 ready() 为 true。
// 未启用、图片路径为空、分辨率不大于 1e-9 或图片读取失败时返回 false，ready() 保持 false。
// 预处理依次为：灰度值不大于 black_threshold 的像素置为 255 作为黑色区域，闭运算，
// 去除面积过小的连通域，膨胀，最后对结果做 8 连通域标记，标记结果保存在 labels_。
bool CrossHoleChecker::initialize(const CrossHoleCheckerConfig &config)
{
    config_ = config;
    ready_ = false;
    mask_.release();
    labels_.release();

    if (!config_.enable)
    {
        return false;
    }

    if (config_.image_path.empty() || config_.image_resolution <= 1e-9)
    {
        return false;
    }

    const cv::Mat gray = cv::imread(config_.image_path, cv::IMREAD_GRAYSCALE);
    if (gray.empty())
    {
        return false;
    }

    // 二值化：THRESH_BINARY_INV 使灰度值不大于阈值的像素变为 255
    cv::Mat binary;
    cv::threshold(gray, binary, config_.black_threshold, 255, cv::THRESH_BINARY_INV);

    // 闭运算：用边长 2 * morph_close_px + 1 的方形核填补黑色区域内的细小缝隙
    if (config_.morph_close_px > 0)
    {
        const int k = config_.morph_close_px * 2 + 1;
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);
    }

    // 去噪：按 8 连通统计黑色连通域，只保留面积不小于 remove_component_area_px 像素的连通域
    if (config_.remove_component_area_px > 1)
    {
        cv::Mat component_labels;
        cv::Mat stats;
        cv::Mat centroids;
        const int component_count =
            cv::connectedComponentsWithStats(binary, component_labels, stats, centroids, 8, CV_32S);

        cv::Mat cleaned = cv::Mat::zeros(binary.size(), CV_8U);
        for (int label = 1; label < component_count; ++label)
        {
            const int area = stats.at<int>(label, cv::CC_STAT_AREA);
            if (area >= config_.remove_component_area_px)
            {
                cleaned.setTo(255, component_labels == label);
            }
        }
        binary = cleaned;
    }

    // 膨胀：用边长 2 * detect_dilate_px + 1 的方形核扩大黑色区域
    if (config_.detect_dilate_px > 0)
    {
        const int k = config_.detect_dilate_px * 2 + 1;
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::dilate(binary, binary, kernel);
    }

    // labels_ 中 0 表示背景，正整数是黑色连通域编号，computeIntervals 用它在轨迹连续
    // 穿过不同连通域时拆分区间
    cv::connectedComponents(binary, labels_, 8, CV_32S);
    mask_ = binary;
    ready_ = true;
    return true;
}

// 掩码图和连通域标记均已加载，可调用 computeIntervals。
bool CrossHoleChecker::ready() const
{
    return ready_ && !mask_.empty() && !labels_.empty();
}

// 像素下标 (col, row) 是否在掩码图范围内。
bool CrossHoleChecker::isInImage(const int col, const int row) const
{
    return col >= 0 && col < mask_.cols && row >= 0 && row < mask_.rows;
}

// 将 map 坐标系下的位置 pos 换算为像素下标，pos 单位 m。结果写入 pixel，无论是否在图内。
// 返回值表示该像素是否在图内。
bool CrossHoleChecker::worldToPixel(const Eigen::Vector2d &pos, PixelCoord &pixel) const
{
    // image_origin 是图像左下角像素的中心，像素边界位于中心两侧各半个像素处，
    // 因此按最近像素中心取整，不把 image_origin 当作图像角点。
    // 图像 row 向下增长，需要用 mask_.rows - 1 减去自下而上的行号
    const int col = static_cast<int>(
        std::floor((pos.x() - config_.image_origin.x()) / config_.image_resolution + 0.5));
    const int y_from_bottom = static_cast<int>(
        std::floor((pos.y() - config_.image_origin.y()) / config_.image_resolution + 0.5));
    const int row = mask_.rows - 1 - y_from_bottom;
    pixel.col = col;
    pixel.row = row;
    return isInImage(col, row);
}

// 生成轨迹时刻 time 落在像素 (col, row) 的采样，time 自轨迹起点计，单位 s。
// 像素在图外时 black 为 false、component 为 0。
CrossHoleChecker::PixelSample CrossHoleChecker::makeSample(const double time, const int col,
                                                           const int row) const
{
    PixelSample sample;
    sample.time = time;
    sample.col = col;
    sample.row = row;
    if (isInImage(col, row))
    {
        sample.black = mask_.at<unsigned char>(row, col) > 0;
        sample.component = labels_.at<int>(row, col);
    }
    return sample;
}

// 把轨迹上相邻两个采样点之间经过的像素追加到 samples，p0 对应时刻 t0，p1 对应时刻 t1。
// 位置单位 m，时刻单位 s。两端点包围盒完全在图外时不追加。
// 沿像素坐标线性插值逐格取点，时刻按同一比例在 t0 到 t1 之间插值，
// 与上一个采样像素相同的点被跳过，使 samples 中相邻元素的像素不重复。
void CrossHoleChecker::appendLineSamples(const Eigen::Vector2d &p0, const Eigen::Vector2d &p1,
                                         const double t0, const double t1,
                                         std::vector<PixelSample> &samples) const
{
    PixelCoord a;
    PixelCoord b;
    worldToPixel(p0, a);
    worldToPixel(p1, b);

    const int min_col = std::min(a.col, b.col);
    const int max_col = std::max(a.col, b.col);
    const int min_row = std::min(a.row, b.row);
    const int max_row = std::max(a.row, b.row);
    if (max_col < 0 || min_col >= mask_.cols || max_row < 0 || min_row >= mask_.rows)
    {
        return;
    }

    // 插值步数取两个方向像素差的较大值；两端点落在同一像素时只补充终点采样
    const int dx = b.col - a.col;
    const int dy = b.row - a.row;
    const int steps = std::max(std::abs(dx), std::abs(dy));

    if (steps == 0)
    {
        const PixelSample sample = makeSample(t1, b.col, b.row);
        if (samples.empty() || samples.back().col != sample.col || samples.back().row != sample.row)
        {
            samples.push_back(sample);
        }
        return;
    }

    for (int k = 0; k <= steps; ++k)
    {
        const double ratio = static_cast<double>(k) / static_cast<double>(steps);
        const int col = static_cast<int>(std::lround(a.col + ratio * dx));
        const int row = static_cast<int>(std::lround(a.row + ratio * dy));
        const double time = t0 + ratio * (t1 - t0);
        const PixelSample sample = makeSample(time, col, row);
        if (!samples.empty() && samples.back().col == sample.col &&
            samples.back().row == sample.row)
        {
            continue;
        }
        samples.push_back(sample);
    }
}

// 结束一段连续的黑色采样，满足长度条件时生成一个穿洞区间追加到 intervals。
// enter_time 与 exit_time 是该段首个和最后一个黑色采样的时刻，单位 s。
// black_count 过少、黑色像素折算长度不足 min_cross_length_m，或持续时间不足
// min_cross_duration 时丢弃。折算长度为像素数乘 image_resolution。
// active_start_time 和 active_end_time 分别为 enter_time 提前 pre_time、exit_time 延后
// post_time，所有时刻限制在 [0, total_duration] 内。
void CrossHoleChecker::finishRun(const double total_duration, const double enter_time,
                                 const double exit_time, const int black_count,
                                 std::vector<MincoTraj_Params::CrossHoleInterval> &intervals) const
{
    if (black_count < config_.min_cross_black_pixels)
    {
        return;
    }

    const double black_length = static_cast<double>(black_count) * config_.image_resolution;
    const double duration = exit_time - enter_time;
    if (black_length + 1e-9 < config_.min_cross_length_m ||
        duration + 1e-9 < config_.min_cross_duration)
    {
        return;
    }

    MincoTraj_Params::CrossHoleInterval interval;
    interval.enter_time = clampDouble(enter_time, 0.0, total_duration);
    interval.exit_time = clampDouble(exit_time, interval.enter_time, total_duration);
    interval.active_start_time =
        clampDouble(interval.enter_time - config_.pre_time, 0.0, total_duration);
    interval.active_end_time = clampDouble(interval.exit_time + config_.post_time,
                                           interval.active_start_time, total_duration);
    interval.black_pixel_count = black_count;
    intervals.push_back(interval);
}

// 按 active_start_time 排序后合并区间：后一区间的 active_start_time 不晚于前一区间的
// active_end_time 加 merge_gap_time 时并入前一区间，取各时刻的并集范围并累加黑色像素数。
void CrossHoleChecker::mergeIntervals(std::vector<MincoTraj_Params::CrossHoleInterval> &intervals,
                                      const double total_duration) const
{
    if (intervals.empty())
    {
        return;
    }

    std::sort(intervals.begin(), intervals.end(),
              [](const MincoTraj_Params::CrossHoleInterval &a,
                 const MincoTraj_Params::CrossHoleInterval &b)
              {
                  return a.active_start_time < b.active_start_time;
              });

    std::vector<MincoTraj_Params::CrossHoleInterval> merged;
    merged.reserve(intervals.size());
    merged.push_back(intervals.front());

    for (size_t i = 1; i < intervals.size(); ++i)
    {
        MincoTraj_Params::CrossHoleInterval &last = merged.back();
        const MincoTraj_Params::CrossHoleInterval &current = intervals[i];
        if (current.active_start_time <= last.active_end_time + config_.merge_gap_time)
        {
            last.enter_time = std::min(last.enter_time, current.enter_time);
            last.exit_time = std::max(last.exit_time, current.exit_time);
            last.active_start_time = std::min(last.active_start_time, current.active_start_time);
            last.active_end_time =
                clampDouble(std::max(last.active_end_time, current.active_end_time),
                            last.active_start_time, total_duration);
            last.black_pixel_count += current.black_pixel_count;
        }
        else
        {
            merged.push_back(current);
        }
    }

    intervals.swap(merged);
}

// 计算轨迹 traj 穿过黑色区域的时间区间，traj 位于 map 坐标系，时间自轨迹起点起算，单位 s。
// 未就绪、轨迹为空或总时长不大于 1e-9 s 时返回空。
// 1. 按 sample_dt 采样轨迹位置，步长下限 1e-3 s，并把相邻采样点之间经过的像素依次记录。
// 2. 顺序扫描像素采样，连续的黑色采样组成一段。段内允许穿插少量白色采样，白色采样
//    累计超过 max_white_gap_pixels 个或间隔超过 max_white_gap_time 时结束该段。
//    段内遇到编号不同的连通域时，在连通域边界处拆分成两段。
// 3. 每段交给 finishRun 过滤并扩展，最后用 mergeIntervals 合并相邻区间。
std::vector<MincoTraj_Params::CrossHoleInterval>
CrossHoleChecker::computeIntervals(const Trajectory<5, 2> &traj) const
{
    std::vector<MincoTraj_Params::CrossHoleInterval> intervals;
    if (!ready() || traj.getPieceNum() <= 0)
    {
        return intervals;
    }

    const double total_duration = traj.getTotalDuration();
    if (total_duration <= 1e-9)
    {
        return intervals;
    }

    // 步骤 1：沿轨迹采样，最后一段补到 total_duration 处的终点
    const double dt = std::max(1e-3, config_.sample_dt);
    std::vector<PixelSample> samples;
    samples.reserve(static_cast<size_t>(total_duration / dt) * 4 + 16);

    double last_time = 0.0;
    Eigen::Vector2d last_pos = traj.getPos(0.0);
    for (double t = dt; t < total_duration; t += dt)
    {
        const Eigen::Vector2d pos = traj.getPos(t);
        appendLineSamples(last_pos, pos, last_time, t, samples);
        last_time = t;
        last_pos = pos;
    }
    appendLineSamples(last_pos, traj.getPos(total_duration), last_time, total_duration, samples);

    // 步骤 2：扫描像素采样。in_run 表示正处在一段黑色采样内，enter_time 与 last_black_time
    // 是该段首个和最近一个黑色采样的时刻，white_gap_count 是最近一个黑色采样之后的白色采样数
    bool in_run = false;
    double enter_time = 0.0;
    double last_black_time = 0.0;
    int black_count = 0;
    int white_gap_count = 0;
    int run_component = 0;

    for (const PixelSample &sample : samples)
    {
        if (sample.black)
        {
            if (!in_run)
            {
                in_run = true;
                enter_time = sample.time;
                black_count = 0;
                run_component = sample.component;
            }
            // 进入另一个连通域：结束当前段，从该采样开始新的一段
            else if (run_component > 0 && sample.component > 0 && sample.component != run_component)
            {
                finishRun(total_duration, enter_time, last_black_time, black_count, intervals);
                enter_time = sample.time;
                black_count = 0;
                run_component = sample.component;
            }

            ++black_count;
            last_black_time = sample.time;
            white_gap_count = 0;
            continue;
        }

        // 白色采样：不在段内则忽略，在段内则累计间隙，间隙过大时以最近的黑色采样结束该段
        if (!in_run)
        {
            continue;
        }

        ++white_gap_count;
        const double white_gap_time = sample.time - last_black_time;
        if (white_gap_count > config_.max_white_gap_pixels ||
            white_gap_time > config_.max_white_gap_time)
        {
            finishRun(total_duration, enter_time, last_black_time, black_count, intervals);
            in_run = false;
            black_count = 0;
            white_gap_count = 0;
            run_component = 0;
        }
    }

    // 轨迹结束时仍在段内，补充结束该段
    if (in_run)
    {
        finishRun(total_duration, enter_time, last_black_time, black_count, intervals);
    }

    // 步骤 3：合并相邻区间
    mergeIntervals(intervals, total_duration);
    return intervals;
}
