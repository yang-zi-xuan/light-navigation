// 标准消息到 Three 显示对象的转换，所有坐标与原 ROS 数据一致。

import * as THREE from 'three';
import { poseOf } from './decode';
import { mapRaster } from './mapRaster';
import { makeCloud, makeScan, type Legend } from './cloudObjects';
import { makeLabel } from './labels';
import { shortType } from './layerKinds';
import { applyPose, disposeObject, line, makeAxes, metricArrow, rosColor } from './threeUtils';
import { covarianceObjects } from './covarianceObjects';
import type { LayerStyle } from './style';
import type { Display, Layer, Pose } from '../api/types';

export { applyPose, disposeObject };

export type DisplayResult = {
  object: THREE.Group;
  count: number; // 点数、位姿数等元素个数，供图层状态显示。
  legend?: Legend; // 连续着色的取值范围。
  warnings?: string[]; // 不影响显示的降级说明，例如缺少字段后的回退。
};

// Pose 和 Odometry 仅绘制 RViz 选择的形状，Axes 与 Arrow 独立配置。
function poseObject(pose: Pose, style: LayerStyle) {
  const group = new THREE.Group();
  applyPose(group, pose);
  group.add(
    style.pose_shape === 'axes'
      ? makeAxes(style.axes_length, style.axes_radius)
      : metricArrow(
          style.shaft_length,
          style.shaft_radius,
          style.head_length,
          style.head_radius,
          style.color,
          style.alpha,
        ),
  );
  return group;
}

// RViz Odometry 只有位置和角度同时小于容差时才跳过该消息，比较消息原 pose。
export function shouldUpdateOdometry(previous: Pose | undefined, next: Pose, style: LayerStyle) {
  if (!previous) return true;
  const positionDistance = new THREE.Vector3()
    .copy(previous.position)
    .distanceTo(new THREE.Vector3().copy(next.position));
  const angleDistance = new THREE.Quaternion()
    .copy(previous.orientation)
    .angleTo(new THREE.Quaternion().copy(next.orientation));
  return !(positionDistance < style.position_tolerance && angleDistance < style.angle_tolerance);
}

// 把源 frame 下的位置经图层变换换到固定坐标系，供跟随相机和尾迹使用。
export function worldPosition(
  position: { x: number; y: number; z: number },
  transform: { translation: THREE.Vector3Like; rotation: THREE.QuaternionLike },
) {
  return new THREE.Vector3(position.x, position.y, position.z)
    .applyQuaternion(new THREE.Quaternion().copy(transform.rotation))
    .add(new THREE.Vector3().copy(transform.translation));
}

// 沿局部 x 轴画四棱锥轮廓表示 Range 的视场；field_of_view 为全角，单位 rad。
function rangeCone(message: any, color: THREE.ColorRepresentation) {
  const length = Math.max(0.01, Number(message.range ?? message.max_range) || 0.01);
  const half =
    Math.tan(Math.min(Math.max(Number(message.field_of_view) || 0.2, 0.01), 3) / 2) * length;
  const corners = [
    { x: length, y: half, z: half },
    { x: length, y: -half, z: half },
    { x: length, y: -half, z: -half },
    { x: length, y: half, z: -half },
  ];
  const origin = { x: 0, y: 0, z: 0 };
  const edges = corners.flatMap((corner) => [origin, corner]);
  return [line(edges, color, true), line([...corners, corners[0]], color)];
}

// 将一条显示信封构成一个 Three 图层组并返回元素数；外层组应用源 frame 到 fixed frame 的 TF。
export function makeDisplay(display: Display, layer: Layer, style: LayerStyle): DisplayResult {
  if (display.error) throw new Error(display.error);
  if (!display.message) throw new Error('缺少显示消息体');
  // String 只供页面状态面板读取，没有空间坐标，也没有 ROS Header。
  if (shortType(display.type) !== 'String' && !display.transform)
    throw new Error('缺少到固定坐标系的 TF');
  const group = new THREE.Group(),
    message = display.message;
  // 顶点保持源坐标，父组四元数先旋转再叠加平移，最终绘制到固定坐标系。
  if (display.transform) {
    group.position.copy(display.transform.translation);
    group.quaternion.copy(display.transform.rotation);
  }
  let count = 0,
    legend: Legend | undefined,
    warnings: string[] = [];
  const tint = rosColor(style.color);
  const anchor = (position?: { x: number; y: number; z: number }) => {
    if (position) group.userData.anchor = worldPosition(position, display.transform!);
  };

  switch (shortType(display.type)) {
    case 'PointCloud2': {
      const cloud = makeCloud(message as any, style, display.transform);
      group.add(cloud.object);
      ({ count, legend, warnings } = cloud);
      break;
    }
    case 'LaserScan': {
      const scan = makeScan(message as any, style);
      group.add(scan.object);
      ({ count, legend, warnings } = scan);
      break;
    }
    case 'OccupancyGrid': {
      const { width, height, resolution, origin } = message.info;
      if (
        !Number.isSafeInteger(width) ||
        !Number.isSafeInteger(height) ||
        width * height > 36000000 ||
        width * height !== message.data.length ||
        width <= 0 ||
        height <= 0 ||
        !Number.isFinite(resolution) ||
        resolution <= 0
      )
        throw new Error('地图尺寸或分辨率不合法');
      // 每格保留原值与 0.1m 等原始分辨率，分块仅改变 GPU 存储。
      const originGroup = mapRaster(
        message.data,
        width,
        height,
        resolution,
        layer.encoding,
        style.alpha,
      );
      applyPose(originGroup, origin);
      group.add(originGroup);
      count = width * height;
      break;
    }
    // 路径点的 pose.position 按消息顺序连线，外层 TF 同样作用于全部轨迹点。
    case 'Path':
      group.add(
        line(
          message.poses.map((p: any) => p.pose.position),
          tint,
          false,
          undefined,
          style.alpha,
        ),
      );
      count = message.poses.length;
      break;
    case 'Se2Path': {
      // An invalidation is an empty display, so the preceding route is removed.
      if (!message.valid) break;
      group.add(
        line(
          message.poses.map((p: Pose) => p.position),
          tint,
          false,
          undefined,
          style.alpha,
        ),
      );
      const stride = Math.max(1, Math.ceil(message.poses.length / 24));
      for (let i = 0; i < message.poses.length; i += stride) {
        const arrow = new THREE.ArrowHelper(
          new THREE.Vector3(1, 0, 0),
          new THREE.Vector3(),
          0.25,
          tint,
          0.08,
          0.05,
        );
        applyPose(arrow, message.poses[i]);
        group.add(arrow);
      }
      count = message.poses.length;
      break;
    }
    case 'RelativeGoalResult':
      if (message.accepted && message.goal?.pose) {
        group.add(poseObject(message.goal.pose, style));
        count = 1;
      }
      break;
    case 'DynamicObstacleArray': {
      if (!message.valid) break;
      for (const obstacle of message.obstacles) {
        const center = obstacle.center,
          velocity = obstacle.velocity;
        // Show the observed physical footprint. The time-growing uncertainty
        // envelope belongs to planning diagnostics and can cover the whole map.
        const radius = Math.max(0.02, obstacle.radius);
        const ring = new THREE.Mesh(
          new THREE.RingGeometry(Math.max(0, radius - 0.035), radius, 32),
          new THREE.MeshBasicMaterial({
            color: tint,
            transparent: style.alpha < 1,
            opacity: style.alpha,
            side: THREE.DoubleSide,
          }),
        );
        ring.position.set(center.x, center.y, 0.06);
        group.add(ring);
        const speed = Math.hypot(velocity.x, velocity.y);
        if (speed >= 0.1)
          group.add(
            new THREE.ArrowHelper(
              new THREE.Vector3(velocity.x / speed, velocity.y / speed, 0),
              new THREE.Vector3(center.x, center.y, 0.07),
              Math.min(0.75, speed * 0.5),
              tint,
              0.12,
              0.08,
            ),
          );
      }
      count = message.obstacles.length;
      break;
    }
    case 'String':
      // Planner/controller text is shown by NavigationStatus, without scene geometry.
      break;
    case 'Odometry':
    case 'PoseStamped':
    case 'PoseWithCovarianceStamped': {
      const pose = poseOf(message);
      if (pose) {
        const marker = poseObject(pose, style);
        // 二维地图的里程计同时显示机体XYZ轴与航向箭头，共用原位姿和
        // 订阅；前端刷新即可生效，无需重启受整套导航监管的网关。
        if (
          layer.view === 'map' &&
          shortType(display.type) === 'Odometry' &&
          style.pose_shape !== 'axes'
        )
          marker.add(makeAxes(style.axes_length, style.axes_radius));
        group.add(marker);
        group.userData.pose = {
          position: { ...pose.position },
          orientation: { ...pose.orientation },
        };
        // 只有里程计提供跟随相机和尾迹使用的锚点，目标位姿不参与。
        if (shortType(display.type) === 'Odometry') anchor(pose.position);
      }
      if (pose) {
        const covariance = covarianceObjects(pose, message.pose?.covariance, style);
        group.add(covariance.object);
        warnings.push(...covariance.warnings);
      }
      count = 1;
      break;
    }
    case 'PoseArray': {
      for (const pose of message.poses as Pose[]) {
        const arrow = new THREE.ArrowHelper(
          new THREE.Vector3(1, 0, 0),
          new THREE.Vector3(),
          0.4,
          tint,
          0.12,
          0.08,
        );
        applyPose(arrow, pose);
        group.add(arrow);
      }
      count = message.poses.length;
      break;
    }
    case 'PointStamped': {
      const sphere = new THREE.Mesh(
        new THREE.SphereGeometry(0.1, 12, 8),
        new THREE.MeshBasicMaterial({ color: tint }),
      );
      sphere.position.set(message.point.x, message.point.y, message.point.z);
      group.add(sphere);
      count = 1;
      break;
    }
    case 'PolygonStamped': {
      const points = message.polygon.points as { x: number; y: number; z: number }[];
      if (points.length)
        group.add(line([...points, points[0]], tint, false, undefined, style.alpha));
      count = points.length;
      break;
    }
    case 'Range': {
      rangeCone(message, tint).forEach((object) => group.add(object));
      count = 1;
      break;
    }
    case 'TFMessage': {
      const tfDisplay = style.tf_display_mode === 'tf';
      // 网关提供真实 fixed->child 和 parent->child，可组合求出父 frame 位姿。
      for (const tf of display.frame_transforms ?? message.transforms ?? []) {
        if (tf.header.frame_id !== display.frame) continue;
        if (style.tf_frames.length && !style.tf_frames.includes(tf.child_frame_id)) continue;
        const scale = tfDisplay ? style.tf_marker_scale : 1;
        const frameObject = new THREE.Group();
        frameObject.name = tf.child_frame_id;
        // 独立 Axes 没有 Frame Timeout，只有 TF Display 按动态链年龄渐隐。
        if (tfDisplay && typeof tf.age_seconds === 'number') {
          const age = Math.max(tf.age_seconds, display.age_seconds ?? 0);
          const receivedAt = display.localTime ?? performance.now();
          frameObject.userData.tfStartedAt = receivedAt - age * 1000;
          frameObject.userData.tfExpiresAt = receivedAt + (style.tf_timeout_seconds - age) * 1000;
          frameObject.userData.tfTimeout = style.tf_timeout_seconds;
        }
        if (!tfDisplay || style.tf_axes) {
          const axes = makeAxes(style.axes_length * scale, style.axes_radius * scale);
          axes.position.copy(tf.transform.translation);
          axes.quaternion.copy(tf.transform.rotation);
          frameObject.add(axes);
        }
        if (tfDisplay && style.labels) {
          const label = makeLabel(tf.child_frame_id, '#ffffff', 0.1 * scale, false);
          label.position.copy(tf.transform.translation);
          frameObject.add(label);
        }
        if (tfDisplay && style.tf_arrows && tf.child_frame_id !== display.frame) {
          const source =
            tf.source_transform ??
            message.transforms?.find((item: any) => item.child_frame_id === tf.child_frame_id);
          if (!source) warnings.push(`TF ${tf.child_frame_id} 缺少父子变换，无法显示父子箭头`);
          else {
            const childWorld = new THREE.Matrix4().compose(
              new THREE.Vector3().copy(tf.transform.translation),
              new THREE.Quaternion().copy(tf.transform.rotation),
              new THREE.Vector3(1, 1, 1),
            );
            const childParent = new THREE.Matrix4().compose(
              new THREE.Vector3().copy(source.transform.translation),
              new THREE.Quaternion().copy(source.transform.rotation),
              new THREE.Vector3(1, 1, 1),
            );
            const parentPosition = new THREE.Vector3().setFromMatrixPosition(
              childWorld.multiply(childParent.invert()),
            );
            const childPosition = new THREE.Vector3().copy(tf.transform.translation);
            const direction = parentPosition.sub(childPosition);
            const distance = direction.length();
            if (distance > 0.001) {
              const headLength = distance < 0.1 * scale ? 0.1 * scale * distance : 0.1 * scale;
              const arrow = metricArrow(
                distance - headLength,
                0.01 * scale,
                headLength,
                0.04 * scale,
                new THREE.Color(0.8, 0.8, 0.3),
                1,
                new THREE.Color(1, 0.1, 0.6),
              );
              arrow.position.copy(childPosition);
              arrow.quaternion.setFromUnitVectors(
                new THREE.Vector3(1, 0, 0),
                direction.normalize(),
              );
              frameObject.add(arrow);
            }
          }
        }
        group.add(frameObject);
        count++;
      }
      const expired = expireTfFrames(group, performance.now());
      if (expired) warnings.push(`${expired} 个 TF 坐标系已超过显示期限`);
      count -= expired;
      break;
    }
    default:
      throw new Error('显示类型待扩展：' + display.type);
  }
  return { object: group, count, legend, warnings: [...(display.warnings ?? []), ...warnings] };
}

// TF Display 按动态链年龄变灰、渐隐及过期；全静态链与独立 Axes 不安装期限。
export function expireTfFrames(object: THREE.Object3D, now: number): number {
  let expired = 0;
  for (const frame of [...object.children]) {
    if (frame.userData.tfExpiresAt === undefined) continue;
    if (frame.userData.tfExpiresAt <= now) {
      object.remove(frame);
      disposeObject(frame);
      expired++;
      continue;
    }
    const age = Math.max(0, (now - frame.userData.tfStartedAt) / 1000);
    const third = frame.userData.tfTimeout / 3;
    const colorFraction = Math.min(1, Math.max(0, (age - third) / third));
    const opacity = Math.min(1, Math.max(0, (frame.userData.tfTimeout - age) / third));
    frame.traverse((child) => {
      const material = (child as THREE.Mesh).material as THREE.MeshBasicMaterial | undefined;
      if (!material?.color) return;
      if (!material.userData.tfColor) material.userData.tfColor = material.color.clone();
      material.color
        .copy(material.userData.tfColor)
        .lerp(new THREE.Color(0.7, 0.7, 0.7), colorFraction);
      material.opacity = opacity;
      material.transparent = opacity < 1 || !!material.map;
    });
  }
  return expired;
}
