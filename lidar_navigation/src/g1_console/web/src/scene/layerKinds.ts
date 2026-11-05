// 消息类型到图层分组与显示家族的映射，图层面板和渲染器共用。

export type Group = { id: string; label: string };

export const GROUPS: Group[] = [
  { id: 'map', label: '地图' },
  { id: 'cloud', label: '点云与扫描' },
  { id: 'pose', label: '轨迹与位姿' },
  { id: 'marker', label: '标记' },
  { id: 'tf', label: '坐标系' },
  { id: 'image', label: '图像' },
];

// 取消息类型最后一段，例如 sensor_msgs/msg/PointCloud2 得到 PointCloud2。
export function shortType(type: string) {
  // Livox 原消息仅在网关中转换为 PointCloud2 显示信封，共用点云分组和样式控件。
  if (type === 'livox_ros_driver2/msg/CustomMsg') return 'PointCloud2';
  return type.split('/').pop() ?? type;
}

// 返回图层所属分组；未识别的类型归入标记组，渲染时会报告待扩展。
export function groupOf(type: string): string {
  switch (shortType(type)) {
    case 'OccupancyGrid':
    case 'SdfMap':
      return 'map';
    case 'PointCloud2':
    case 'LaserScan':
      return 'cloud';
    case 'Path':
    case 'Se2Path':
    case 'DynamicObstacleArray':
    case 'RelativeGoalResult':
    case 'Odometry':
    case 'PoseStamped':
    case 'PoseArray':
    case 'PoseWithCovarianceStamped':
    case 'PointStamped':
    case 'PolygonStamped':
    case 'Range':
      return 'pose';
    case 'String':
      return 'marker';
    case 'TFMessage':
      return 'tf';
    case 'Image':
    case 'CompressedImage':
      return 'image';
    default:
      return 'marker';
  }
}

// 图像类图层显示在场景右下角的图像面板，不进入三维场景。
export function isImage(type: string) {
  return groupOf(type) === 'image';
}
