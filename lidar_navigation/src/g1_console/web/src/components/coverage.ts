// 显示能力覆盖声明：与 RViz、PlotJuggler 常用功能逐项对照，设置页直接展示。

export type Level = 'full' | 'partial' | 'none';

export type CoverageItem = { name: string; level: Level; note: string };

export const LEVEL_TEXT: Record<Level, string> = {
  full: '已支持',
  partial: '部分支持',
  none: '不提供',
};

// RViz 常用显示类型与工具。结论按本包 renderer 源码与单元测试得出，未与 RViz 逐像素对比。
export const RVIZ_COVERAGE: CoverageItem[] = [
  {
    name: 'Grid、Axes',
    level: 'full',
    note: '按各视图 RViz 的启用状态、单元尺寸、颜色和轴尺寸显示',
  },
  {
    name: 'PointCloud2',
    level: 'full',
    note: '参考配置的 FlatColor、Intensity、AxisColor、Points 与 Flat Squares；逐帧 TF 和历史有界，未做实机同帧像素对照',
  },
  { name: 'LaserScan', level: 'full', note: '极坐标展开为扫描平面点，无效射线跳过' },
  {
    name: 'Map',
    level: 'full',
    note: '导航 ESDF 沿用 RViz map 灰度 palette、origin 和原始占据编码',
  },
  {
    name: 'Path、Pose、PoseArray、PointStamped、Polygon',
    level: 'full',
    note: '路径折线、位姿箭头、位姿数组、点与闭合多边形',
  },
  {
    name: 'Odometry',
    level: 'partial',
    note: '参考 Keep 1、Axes/Arrow 和更新阈值；协方差按消息显示，保留采样和相机差异',
  },
  { name: 'Range', level: 'full', note: '沿局部 x 轴的四棱锥视场' },
  {
    name: 'TF',
    level: 'full',
    note: '参考帧选择、轴、父子箭头及名称；从真实缓存查询静态链，缺 TF 报告具体原因',
  },
  {
    name: 'Image、CompressedImage',
    level: 'full',
    note: 'rgb8、bgr8、rgba8、bgra8、mono8、mono16、16UC1、32FC1 与 jpeg、png',
  },
  {
    name: 'Marker、MarkerArray',
    level: 'partial',
    note: '导航 Marker 按消息颜色、透明度和米制线宽显示，保留 ns/id、删除和寿命；网格模型不支持',
  },
  {
    name: '测距、2D Goal Pose',
    level: 'full',
    note: '地面两点测距；目标只发布到配置的固定 PoseStamped 话题，不判断到达',
  },
  {
    name: 'Publish Point、2D Pose Estimate',
    level: 'none',
    note: '属于写入类工具，未经导航接口核验前不开放',
  },
  {
    name: 'RobotModel、InteractiveMarker、DepthCloud、Camera 视锥',
    level: 'none',
    note: '需要模型资源或双向交互，可使用高级工作台',
  },
];

// PlotJuggler 常用功能。
export const PLOT_COVERAGE: CoverageItem[] = [
  {
    name: '时间曲线、多图表',
    level: 'full',
    note: '最多 4 个图表，每图最多 8 条序列，窗口 5 秒到 2 分钟',
  },
  { name: 'XY 轨迹', level: 'full', note: '第一条序列作 X，第二条作 Y，保持等比例' },
  { name: '光标读数、统计、暂停', level: 'full', note: '最新、最小、最大、平均值，暂停后窗口固定' },
  { name: 'CSV 导出', level: 'full', note: '导出当前窗口内全部可见序列' },
  {
    name: '任意话题订阅',
    level: 'full',
    note: '最多 12 个话题，每话题最高 30 Hz；点云、图像、地图与 Marker 通过图层显示',
  },
  {
    name: '数组与名称标注、四元数转欧拉角',
    level: 'full',
    note: '长度不超过 16 的数组展开；JointState 按关节名标注；四元数派生 roll、pitch、yaw',
  },
  { name: '函数变换、自定义公式、滤波', level: 'none', note: '不提供，可导出 CSV 后处理' },
  {
    name: 'rosbag 加载与回放',
    level: 'none',
    note: '不提供，回放使用独立 ROS domain 后经本控制台观察',
  },
];
