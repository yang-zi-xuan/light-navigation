// 轨迹穿越狗洞区域的时间区间检测。
// 从黑白掩码图片读取狗洞区域，沿轨迹逐点采样并映射到图片像素，把连续落在黑色区域内的
// 采样合并为穿越区间，再按前后留量扩展出生效时间窗。区间随 MincoTrajectory 消息的
// cross_hole_* 字段发布，gcopter_param.yaml 将其用作狗洞伸缩区间。
// 实现位于 cross_hole_checker.cpp。
#ifndef CROSS_HOLE_CHECKER_HPP
#define CROSS_HOLE_CHECKER_HPP

#include "gcopter/traj_representation.hpp"
#include "gcopter/trajectory.hpp"

#include <Eigen/Eigen>
#include <opencv2/core.hpp>

#include <string>
#include <vector>

// CrossHoleChecker 的配置。字段由 global_planning.hpp 从 gcopter.CrossHole.* 参数读入。
struct CrossHoleCheckerConfig
{
    bool enable = false;                // 是否启用检测，false 时 initialize 直接返回失败
    std::string image_path;             // 掩码图片路径，按灰度图读取
    // 图片左下角像素中心对应的世界坐标，单位 m
    Eigen::Vector2d image_origin = Eigen::Vector2d(-14.1, -7.6);
    double image_resolution = 0.05;     // 每个像素的边长，单位 m
    int black_threshold = 128;          // 灰度不高于该值的像素判为黑色，取值 0 到 255
    int morph_close_px = 1;             // 形态学闭运算半径，单位像素，0 表示不处理
    int remove_component_area_px = 3;   // 面积小于该值的黑色连通域被去除，不大于 1 时不处理
    int detect_dilate_px = 1;           // 检测前对黑色区域的膨胀半径，单位像素，0 表示不处理
    double sample_dt = 0.01;            // 沿轨迹采样的时间间隔，单位 s，内部下限 1e-3
    int min_cross_black_pixels = 4;     // 一次穿越至少经过的黑色像素数
    double min_cross_length_m = 0.15;   // 穿越的最短长度，按黑色像素数乘 image_resolution 估算，单位 m
    double min_cross_duration = 0.03;   // 一次穿越的最短持续时间，单位 s
    int max_white_gap_pixels = 1;       // 穿越中允许连续出现的白色像素数
    double max_white_gap_time = 0.03;   // 穿越中允许的白色间隙最长时间，单位 s
    double merge_gap_time = 0.15;       // 相邻生效时间窗间隔不超过该值时合并，单位 s
    double pre_time = 0.6;              // 生效时间窗在进入时刻之前提前的时长，单位 s
    double post_time = 0.4;             // 生效时间窗在离开时刻之后延后的时长，单位 s
};

// 掩码图片上的穿越区间检测器。initialize 成功后，computeIntervals 可对任意轨迹重复调用。
class CrossHoleChecker
{
  public:
    // 读取并预处理掩码图片，成功时 ready() 为 true。
    // 预处理顺序：灰度阈值反相二值化、闭运算、小连通域去除、膨胀、连通域标记。
    // 未启用、路径为空、分辨率非正或图片读取失败时返回 false。
    bool initialize(const CrossHoleCheckerConfig &config);

    // 掩码和连通域标签均已就绪时为 true。
    bool ready() const;

    // 计算 traj 穿越黑色区域的时间区间，时间以轨迹起点为 0，单位 s。
    // 未就绪、轨迹无分段或总时长近似为 0 时返回空列表。
    std::vector<MincoTraj_Params::CrossHoleInterval>
    computeIntervals(const Trajectory<5, 2> &traj) const;

  private:
    // 轨迹采样点对应的一个像素：采样时间、像素位置、是否为黑色及所属连通域。
    struct PixelSample
    {
        double time = 0.0;
        int col = 0;
        int row = 0;
        bool black = false;
        int component = 0; // 连通域标签，0 为背景或图片之外
    };

    // 图片像素坐标，row 从图片顶部向下计数。
    struct PixelCoord
    {
        int col = 0;
        int row = 0;
    };

    // 世界坐标转像素坐标，返回像素是否在图片范围内，超出范围时 pixel 仍保存计算结果。
    bool worldToPixel(const Eigen::Vector2d &pos, PixelCoord &pixel) const;

    bool isInImage(const int col, const int row) const;

    // 生成 (col, row) 处的采样，图片之外的位置按白色处理。
    PixelSample makeSample(const double time, const int col, const int row) const;

    // 把世界坐标线段 p0 到 p1 离散为经过的像素序列并追加到 samples，
    // 采样时间在 t0 到 t1 之间线性插值，与上一采样相同的像素不重复记录。
    // 线段的像素包围盒完全位于图片之外时不追加任何采样。
    void appendLineSamples(const Eigen::Vector2d &p0, const Eigen::Vector2d &p1, const double t0,
                           const double t1, std::vector<PixelSample> &samples) const;

    // 结束一段连续黑色采样。黑色像素数、长度或持续时间不足时丢弃，
    // 否则生成含生效时间窗的区间并追加到 intervals，时间均限制在 [0, total_duration]。
    void finishRun(const double total_duration, const double enter_time, const double exit_time,
                   const int black_count,
                   std::vector<MincoTraj_Params::CrossHoleInterval> &intervals) const;

    // 按生效起点排序，把间隔不超过 merge_gap_time 的区间合并为一个。
    void mergeIntervals(std::vector<MincoTraj_Params::CrossHoleInterval> &intervals,
                        const double total_duration) const;

    CrossHoleCheckerConfig config_;
    cv::Mat mask_;   // 预处理后的黑色掩码，CV_8U，非零为黑色
    cv::Mat labels_; // mask_ 的 8 连通域标签，CV_32S，0 为背景
    bool ready_ = false;
};

#endif
