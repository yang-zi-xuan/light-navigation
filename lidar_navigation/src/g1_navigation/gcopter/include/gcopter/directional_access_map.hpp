// 方向限制地图。
// 用四张黑白图片分别标出禁止向上、向下、向左、向右通行的区域，按 SDFMap 的栅格划分
// 换算为每个栅格的 8 邻域方向禁行掩码，供 JPS 搜索判断一步移动是否允许。
// 方向约定：E 为 +x，N 为 +y，与 SDFMap 栅格索引增长方向一致。
#ifndef DIRECTIONAL_ACCESS_MAP_HPP
#define DIRECTIONAL_ACCESS_MAP_HPP

#include "gcopter/sdf_map.hpp"

#include <Eigen/Eigen>
#include <opencv2/core.hpp>

#include <cstdint>
#include <string>
#include <vector>

// DirectionalAccessMap 的配置，路径为空的方向层视为未提供。
struct DirectionalAccessMapConfig
{
    bool enable = false;                // 是否启用，false 时 initialize 返回失败
    std::string block_up_image_path;    // 黑色区域内禁止向 +y 方向移动的图片
    std::string block_down_image_path;  // 黑色区域内禁止向 -y 方向移动的图片
    std::string block_left_image_path;  // 黑色区域内禁止向 -x 方向移动的图片
    std::string block_right_image_path; // 黑色区域内禁止向 +x 方向移动的图片
    // 四张图片共用的左下角像素中心世界坐标，单位 m
    Eigen::Vector2d image_origin = Eigen::Vector2d(-14.1, -7.6);
    double image_resolution = 0.05;   // 每个像素的边长，单位 m
    int black_threshold = 128;        // 灰度不高于该值的像素判为黑色，取值 0 到 255
    int morph_close_px = 0;           // 形态学闭运算半径，单位像素，0 表示不处理
    int detect_dilate_px = 0;         // 黑色区域的膨胀半径，单位像素，0 表示不处理
    bool apply_to_both_cells = true;  // 移动的起点和终点栅格的禁行方向都生效，false 时只看起点
    bool strict_diagonal = true;      // 斜向移动还要求相应的两个轴向移动都被允许
};

// 栅格级的方向禁行表。先 initialize 加载图片，再对具体 SDFMap 调用 buildForGrid，
// 之后 canMove 等查询才有效。栅格索引为 (x, y)，线性下标为 x + y * x_dim_。
class DirectionalAccessMap
{
  public:
    // 保存配置并加载四张方向图片，清除此前的建表结果。
    // 至少一张图片加载成功时返回 true。未启用或 image_resolution 非正时不加载并返回 false。
    bool initialize(const DirectionalAccessMapConfig &config);

    // 按 map 的原点、分辨率与尺寸，为每个栅格中心查询四个方向层，生成禁行掩码和
    // 方向事件标记。尚未调用 initialize、未启用、没有已加载图片或地图尺寸非正时返回 false。
    bool buildForGrid(const sdf_map::SDFMap &map);

    // 已启用、已建表且至少加载一张图片时为 true。其余查询在未生效时视为无方向限制。
    bool active() const;

    // 加载成功的方向图片数量。
    int loadedLayerCount() const;

    // 判断从栅格 (x, y) 沿 (dx, dy) 走一步是否允许，dx 与 dy 取值 -1、0、1。
    // 未生效时恒为 true。越界或 (dx, dy) 不是 8 邻域方向时为 false。
    bool canMove(const int x, const int y, const int dx, const int dy) const;

    // 栅格 (x, y) 自身的禁行方向位掩码，位定义见 DirectionBit。未生效或越界时为 0。
    std::uint8_t forbiddenMask(const int x, const int y) const;

    // 栅格 (x, y) 经 canMove 判定后仍允许的方向位掩码。未生效或越界时为 0。
    std::uint8_t allowedDirectionMask(const int x, const int y) const;

    // 栅格 (x, y) 是否为方向事件，即自身或 8 邻域内存在带禁行方向的栅格。
    // JPS 在这些栅格上不能套用标准剪枝规则。
    bool isDirectionalEvent(const int x, const int y) const;

    // 方向事件栅格上是否只剩 N、S 方向可走，且至少有一个。
    bool isVerticalOnly(const int x, const int y) const;

    // 方向事件栅格总数，buildForGrid 之后有效。
    int directionalEventCount() const;

    // 把单步位移 (dx, dy) 转为对应的方向位，不是 8 邻域方向时返回 0。
    static std::uint8_t directionBit(const int dx, const int dy);

  private:
    // 8 个邻域方向的位定义，E 为 +x，N 为 +y。
    enum DirectionBit : std::uint8_t
    {
        DIR_E = 1u << 0,
        DIR_W = 1u << 1,
        DIR_N = 1u << 2,
        DIR_S = 1u << 3,
        DIR_NE = 1u << 4,
        DIR_NW = 1u << 5,
        DIR_SE = 1u << 6,
        DIR_SW = 1u << 7
    };

    // 一个方向层：图片路径、二值掩码及该层黑色区域禁止的方向位。
    struct Layer
    {
        std::string path;
        cv::Mat mask; // CV_8U，非零为黑色
        std::uint8_t forbidden_bits = 0u;
        bool loaded = false;
    };

    // 图片像素坐标，row 从图片顶部向下计数。
    struct PixelCoord
    {
        int col = 0;
        int row = 0;
    };

    // 读取 layer.path 并按配置二值化、闭运算和膨胀，结果写入 layer.mask。
    bool loadLayer(Layer &layer) const;

    // 世界坐标转该层图片的像素坐标，返回是否落在图片范围内。层未加载时返回 false。
    bool worldToPixel(const Layer &layer, const Eigen::Vector2d &pos, PixelCoord &pixel) const;

    // 世界坐标 pos 在该层图片中是否为黑色，图片之外按非黑色处理。
    bool isBlack(const Layer &layer, const Eigen::Vector2d &pos) const;

    bool isInGrid(const int x, const int y) const;

    // 只检查单个方向 (dx, dy) 是否被禁行位挡住，不处理斜向移动的轴向附加条件。
    bool directionAllowedDirect(const int x, const int y, const int dx, const int dy) const;

    DirectionalAccessMapConfig config_;
    Layer block_up_;
    Layer block_down_;
    Layer block_left_;
    Layer block_right_;
    int x_dim_ = 0; // 当前建表所用 SDFMap 在 x、y 方向的栅格数
    int y_dim_ = 0;
    bool initialized_ = false;
    bool built_ = false;
    int loaded_layer_count_ = 0;
    int directional_event_count_ = 0;
    std::vector<std::uint8_t> forbidden_masks_;   // 每个栅格的禁行方向位，下标 x + y * x_dim_
    std::vector<std::uint8_t> directional_events_; // 每个栅格是否为方向事件，取值 0 或 1
};

#endif
