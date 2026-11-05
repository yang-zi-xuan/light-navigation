// 方向通行限制地图的实现。
// 地图由上、下、左、右四张掩码图组成，掩码图中的黑色像素表示该位置禁止朝对应方向
// 移动，上为 map 坐标系 +y，下为 -y，左为 -x，右为 +x。initialize 加载掩码图，
// buildForGrid 把掩码图按 SDFMap 栅格重采样为每个栅格的 8 方向禁行位，
// canMove 等查询接口供 JPS 搜索判断栅格间的移动是否允许。
#include "gcopter/directional_access_map.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

// 重置状态并加载四张方向掩码图，返回是否至少加载成功一张。
// 未启用或 image_resolution 不大于 1e-9 时返回 false，不加载任何图。
// 每张掩码图禁止的方向位：上禁 NW、N、NE，下禁 SW、S、SE，左禁 NW、W、SW，右禁 NE、E、SE。
bool DirectionalAccessMap::initialize(const DirectionalAccessMapConfig &config)
{
    config_ = config;
    initialized_ = true;
    built_ = false;
    loaded_layer_count_ = 0;
    directional_event_count_ = 0;
    forbidden_masks_.clear();
    directional_events_.clear();
    x_dim_ = 0;
    y_dim_ = 0;

    block_up_ = Layer{};
    block_down_ = Layer{};
    block_left_ = Layer{};
    block_right_ = Layer{};

    block_up_.path = config_.block_up_image_path;
    block_up_.forbidden_bits = DIR_NW | DIR_N | DIR_NE;
    block_down_.path = config_.block_down_image_path;
    block_down_.forbidden_bits = DIR_SW | DIR_S | DIR_SE;
    block_left_.path = config_.block_left_image_path;
    block_left_.forbidden_bits = DIR_NW | DIR_W | DIR_SW;
    block_right_.path = config_.block_right_image_path;
    block_right_.forbidden_bits = DIR_NE | DIR_E | DIR_SE;

    if (!config_.enable || config_.image_resolution <= 1e-9)
    {
        return false;
    }

    loaded_layer_count_ += loadLayer(block_up_) ? 1 : 0;
    loaded_layer_count_ += loadLayer(block_down_) ? 1 : 0;
    loaded_layer_count_ += loadLayer(block_left_) ? 1 : 0;
    loaded_layer_count_ += loadLayer(block_right_) ? 1 : 0;
    return loaded_layer_count_ > 0;
}

// 读取 layer.path 指向的灰度图并生成黑色区域掩码，路径为空或读取失败时返回 false。
// 灰度值不大于 black_threshold 的像素置为 255，再按配置做闭运算和膨胀。
bool DirectionalAccessMap::loadLayer(Layer &layer) const
{
    layer.loaded = false;
    layer.mask.release();

    if (layer.path.empty())
    {
        return false;
    }

    const cv::Mat gray = cv::imread(layer.path, cv::IMREAD_GRAYSCALE);
    if (gray.empty())
    {
        return false;
    }

    cv::Mat binary;
    cv::threshold(gray, binary, config_.black_threshold, 255, cv::THRESH_BINARY_INV);

    // 闭运算和膨胀都使用边长 2 * px + 1 的方形核
    if (config_.morph_close_px > 0)
    {
        const int k = config_.morph_close_px * 2 + 1;
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);
    }

    if (config_.detect_dilate_px > 0)
    {
        const int k = config_.detect_dilate_px * 2 + 1;
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::dilate(binary, binary, kernel);
    }

    layer.mask = binary;
    layer.loaded = true;
    return true;
}

// 按 map 的栅格划分生成每个栅格的方向禁行位和拓扑事件标记。
// 1. 取各栅格中心的 map 坐标，查询四张掩码图，命中黑色像素的层把禁止方向位并入该栅格。
// 2. 把禁行位非零的栅格及其 3x3 邻域标记为拓扑事件。
// 未初始化、未启用、没有加载成功的掩码图或栅格尺寸非法时返回 false。
bool DirectionalAccessMap::buildForGrid(const sdf_map::SDFMap &map)
{
    built_ = false;
    x_dim_ = map.getSize().x();
    y_dim_ = map.getSize().y();
    forbidden_masks_.assign(static_cast<std::size_t>(x_dim_ * y_dim_), 0u);
    directional_events_.assign(static_cast<std::size_t>(x_dim_ * y_dim_), 0u);
    directional_event_count_ = 0;

    if (!initialized_ || !config_.enable || loaded_layer_count_ <= 0 || x_dim_ <= 0 || y_dim_ <= 0)
    {
        return false;
    }

    const Eigen::Vector2d map_origin = map.getOrigin();
    const double map_scale = map.getScale();

    // 步骤 1：栅格 (x, y) 的中心为 origin + (x + 0.5, y + 0.5) * scale，单位 m
    for (int y = 0; y < y_dim_; ++y)
    {
        for (int x = 0; x < x_dim_; ++x)
        {
            const Eigen::Vector2d world_pos =
                map_origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * map_scale;

            std::uint8_t mask = 0u;
            if (isBlack(block_up_, world_pos))
            {
                mask |= block_up_.forbidden_bits;
            }
            if (isBlack(block_down_, world_pos))
            {
                mask |= block_down_.forbidden_bits;
            }
            if (isBlack(block_left_, world_pos))
            {
                mask |= block_left_.forbidden_bits;
            }
            if (isBlack(block_right_, world_pos))
            {
                mask |= block_right_.forbidden_bits;
            }
            forbidden_masks_[static_cast<std::size_t>(x + y * x_dim_)] = mask;
        }
    }

    built_ = true;

    // 步骤 2：标准 JPS 通过检查当前栅格周围 3x3 邻域判断邻居是否被支配。
    // 任何接触方向掩码的窗口，其边的连通关系不再均匀，标准剪枝的证明不再成立。
    // 因此把禁行位非零的栅格及其切比雪夫距离 1 的邻域标记为必须处理的拓扑事件，
    // 此范围之外的局部支配窗口与无限制的 8 连通栅格相同。
    for (int y = 0; y < y_dim_; ++y)
    {
        for (int x = 0; x < x_dim_; ++x)
        {
            if (forbidden_masks_[static_cast<std::size_t>(x + y * x_dim_)] == 0u)
            {
                continue;
            }
            for (int offset_y = -1; offset_y <= 1; ++offset_y)
            {
                for (int offset_x = -1; offset_x <= 1; ++offset_x)
                {
                    const int nx = x + offset_x;
                    const int ny = y + offset_y;
                    if (!isInGrid(nx, ny))
                    {
                        continue;
                    }
                    directional_events_[static_cast<std::size_t>(nx + ny * x_dim_)] = 1u;
                }
            }
        }
    }
    directional_event_count_ = static_cast<int>(std::count(
        directional_events_.begin(), directional_events_.end(), static_cast<std::uint8_t>(1u)));
    return true;
}

// 限制地图已按当前栅格构建完成，查询接口才会给出限制结果。
bool DirectionalAccessMap::active() const
{
    return initialized_ && built_ && config_.enable && loaded_layer_count_ > 0 &&
           !forbidden_masks_.empty();
}

// 成功加载的掩码图数量，范围 0 到 4。
int DirectionalAccessMap::loadedLayerCount() const
{
    return loaded_layer_count_;
}

// 栅格索引增量 (dx, dy) 对应的方向位，x 增大为 E，y 增大为 N。不是 8 邻域方向时返回 0。
std::uint8_t DirectionalAccessMap::directionBit(const int dx, const int dy)
{
    if (dx == 1 && dy == 0)
        return DIR_E;
    if (dx == -1 && dy == 0)
        return DIR_W;
    if (dx == 0 && dy == 1)
        return DIR_N;
    if (dx == 0 && dy == -1)
        return DIR_S;
    if (dx == 1 && dy == 1)
        return DIR_NE;
    if (dx == -1 && dy == 1)
        return DIR_NW;
    if (dx == 1 && dy == -1)
        return DIR_SE;
    if (dx == -1 && dy == -1)
        return DIR_SW;
    return 0u;
}

// 将 map 坐标系下的位置 pos 换算为 layer 掩码图的像素下标，写入 pixel，pos 单位 m。
// 掩码图未加载时返回 false；否则返回该像素是否在图内。
bool DirectionalAccessMap::worldToPixel(const Layer &layer, const Eigen::Vector2d &pos,
                                        PixelCoord &pixel) const
{
    if (!layer.loaded || layer.mask.empty() || config_.image_resolution <= 1e-9)
    {
        return false;
    }

    // image_origin 是图像左下角像素的中心，按最近像素中心取整。
    // 图像 row 向下增长，需要用 rows - 1 减去自下而上的行号
    const int col = static_cast<int>(
        std::floor((pos.x() - config_.image_origin.x()) / config_.image_resolution + 0.5));
    const int y_from_bottom = static_cast<int>(
        std::floor((pos.y() - config_.image_origin.y()) / config_.image_resolution + 0.5));
    const int row = layer.mask.rows - 1 - y_from_bottom;
    pixel.col = col;
    pixel.row = row;
    return col >= 0 && col < layer.mask.cols && row >= 0 && row < layer.mask.rows;
}

// pos 处在 layer 掩码图中是否为黑色区域，掩码图未加载或 pos 在图外时返回 false。
bool DirectionalAccessMap::isBlack(const Layer &layer, const Eigen::Vector2d &pos) const
{
    PixelCoord pixel;
    if (!worldToPixel(layer, pos, pixel))
    {
        return false;
    }
    return layer.mask.at<unsigned char>(pixel.row, pixel.col) > 0;
}

// 栅格索引 (x, y) 是否在 buildForGrid 记录的栅格范围内。
bool DirectionalAccessMap::isInGrid(const int x, const int y) const
{
    return x >= 0 && x < x_dim_ && y >= 0 && y < y_dim_;
}

// 栅格 (x, y) 的禁行方向位集合。未激活或栅格在范围外时返回 0。
std::uint8_t DirectionalAccessMap::forbiddenMask(const int x, const int y) const
{
    if (!active() || !isInGrid(x, y))
    {
        return 0u;
    }
    return forbidden_masks_[static_cast<std::size_t>(x + y * x_dim_)];
}

// 栅格 (x, y) 允许移动的方向位集合，逐个 8 邻域方向调用 canMove 得到。
// 未激活或栅格在范围外时返回 0，调用方需先用 active() 区分无限制与全部禁止。
std::uint8_t DirectionalAccessMap::allowedDirectionMask(const int x, const int y) const
{
    if (!active() || !isInGrid(x, y))
    {
        return 0u;
    }

    static const int directions[8][2] = {{1, 0}, {-1, 0}, {0, 1},  {0, -1},
                                         {1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
    std::uint8_t allowed = 0u;
    for (const auto &direction : directions)
    {
        if (canMove(x, y, direction[0], direction[1]))
        {
            allowed |= directionBit(direction[0], direction[1]);
        }
    }
    return allowed;
}

// 栅格 (x, y) 是否为拓扑事件栅格，即禁行位非零的栅格或其 3x3 邻域内的栅格。
bool DirectionalAccessMap::isDirectionalEvent(const int x, const int y) const
{
    if (!active() || !isInGrid(x, y) || directional_events_.empty())
    {
        return false;
    }
    return directional_events_[static_cast<std::size_t>(x + y * x_dim_)] != 0u;
}

// 栅格 (x, y) 是否为拓扑事件栅格，且允许的移动方向只有 N 和 S，即沿 y 轴。
bool DirectionalAccessMap::isVerticalOnly(const int x, const int y) const
{
    if (!isDirectionalEvent(x, y))
    {
        return false;
    }
    const std::uint8_t allowed = allowedDirectionMask(x, y);
    const std::uint8_t vertical = DIR_N | DIR_S;
    return (allowed & vertical) != 0u && (allowed & static_cast<std::uint8_t>(~vertical)) == 0u;
}

// buildForGrid 标记的拓扑事件栅格总数。
int DirectionalAccessMap::directionalEventCount() const
{
    return directional_event_count_;
}

// 只检查从 (x, y) 朝 (dx, dy) 移动一步本身是否被禁止，不检查斜向移动的两个分量。
// 未激活时恒为允许；起点或终点在栅格外、(dx, dy) 不是 8 邻域方向时为禁止。
// 起点栅格的禁行位包含该方向即禁止；apply_to_both_cells 为真时，终点栅格的禁行位
// 包含同一方向也禁止。
bool DirectionalAccessMap::directionAllowedDirect(const int x, const int y, const int dx,
                                                  const int dy) const
{
    if (!active())
    {
        return true;
    }

    const int nx = x + dx;
    const int ny = y + dy;
    if (!isInGrid(x, y) || !isInGrid(nx, ny))
    {
        return false;
    }

    const std::uint8_t bit = directionBit(dx, dy);
    if (bit == 0u)
    {
        return false;
    }

    if ((forbiddenMask(x, y) & bit) != 0u)
    {
        return false;
    }
    if (config_.apply_to_both_cells && (forbiddenMask(nx, ny) & bit) != 0u)
    {
        return false;
    }
    return true;
}

// 从栅格 (x, y) 朝 (dx, dy) 移动一步是否允许，(dx, dy) 取值 -1、0、1。
// 未激活时恒为允许。strict_diagonal 为真时，斜向移动还要求两个轴向分量
// (dx, 0) 与 (0, dy) 各自被允许。
bool DirectionalAccessMap::canMove(const int x, const int y, const int dx, const int dy) const
{
    if (!active())
    {
        return true;
    }

    if (!directionAllowedDirect(x, y, dx, dy))
    {
        return false;
    }

    if (config_.strict_diagonal && dx != 0 && dy != 0)
    {
        return directionAllowedDirect(x, y, dx, 0) && directionAllowedDirect(x, y, 0, dy);
    }
    return true;
}
