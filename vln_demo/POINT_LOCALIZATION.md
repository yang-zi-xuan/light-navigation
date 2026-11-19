# 按键和指尖三维定位

定位完成后，可根据纸面回弹或独立开关反馈验收实际按压。[按键验收与开关配置](PRESS_VERIFICATION.md)

模型调用 `robot_observe`，在返回的 JPEG 中选择同一物点，保存每张图的 `image_id`、横坐标 `u` 和纵坐标 `v`。实际传给模型的分辨率见 `jpeg_width` 和 `jpeg_height`。随后调用 `robot_locate_point` 并读取 `position_body_m`（骨盆系前、左、上）和 `quality.uncertainty_m`（基于实测标定误差、2 像素选点误差以及视差的线性化空间误差估计）。调整站位后重新定位。误差与键半径相当时只能用于接近，按压要再用图像和独立反馈验证。

- 固定面板用 `point_kind="static_target"`。底盘在每个站位停稳后拍摄，两次观察之间应有侧向位移。使用两台相机时也可以保持一个站位。各条视线应在同一点前方相交。普通图与高清图若来自同一个镜头、同一时刻，只算一个视角。
- 保持中的食指用 `point_kind="held_fingertip"`，在一次观测中选择两台已标定相机。帧时间差最多 100 毫秒，手臂与底盘在拍摄时均应保持静止。模型应在两图中标注同一个指垫前缘。可用性依赖手机和 Pocket 4 同时看见它。
- 工具把每张图绑定到同一地图会话内的六维雷达里程计，检查站稳情况，并用定位时的实测腰关节角度和手臂模型，把结果换算到当前骨盆系。高度变化、机身倾斜和转腰均进入计算。换了相机、安装位置、裁切或云台工作模式需重新核对标定。两图选错同一个相邻键仍可能有很小的几何误差。

## 现场安装标定

1. 固定手机或 Pocket 4、焦距、裁切和分辨率，在实际取图通路上拍摄标定板。用相机标定程序（例如 OpenCV `calibrateCamera`）取得该 JPEG 的 `[fx,fy,cx,cy]` 和 Brown–Conrady 畸变系数 `[k1,k2,p1,p2,k3]`。普通和高清图按各自实际输入保存档案。
2. 确认雷达与摄像机底座都固定在同一段上身刚体。`g1_base_link` 是雷达里程计输出的机体参考系，使用该机现行雷达安装外参确定其原点和方向。记录用于测量时三个腰轴实测角度（yaw、roll、pitch，弧度），整套测量保持该腰姿。以骨盆中心为原点，量出工作空间中至少六个不共面的基准点和至少四个另外的验证点，单位为米。取图标注这些点的像素。验证点应分布在按键区域及其邻近深度。用多个代表性站姿、伸臂姿态和雷达机位验证并记录误差。`pose_error_m` 与 `pose_error_deg` 需包含相机、腰关节读数、雷达和图像同步误差，`pixel_error_px` 取独立观测的重投影容差。
3. 制作 JSON 测量文件。顶层 `profiles` 以 `phone`、`phone_hd`、`pocket4` 或 `pocket4_hd` 为键。每个档案填 `id`（硬件、安装与标定版本）、与图像一致的 `frame_id`、`jpeg_size: [宽,高]`、`intrinsics`、`distortion`、上述三个实测误差及 `fit_points`、`validation_points`。两个点集均为形如 `{"body_m":[x,y,z],"pixel":[u,v]}` 的列表。Pocket 4 档案另外填 `gimbal` 对象中的 `pan_deg`、`tilt_deg`、`zoom_ratio`、`zoom_source`（device 或 digital）、`angle_tolerance_deg` 和 `zoom_tolerance`。云台底座倾斜可能触发稳定器调整，故还要记录标定时向上单位向量在雷达参考系中的 `up_in_navigation_reference`（即 `R_map_from_reference` 的第三行）及试验验证的 `base_tilt_tolerance_deg`。锁定云台工作模式并使用实测的角度和变焦范围。
4. JSON 顶层另填 `navigation_reference`。其 `frame_id` 填 `g1_base_link`，`rigid_mount` 填 `torso`，`calibration_waist_rad` 填步骤 2 的腰角，`error_m` 和 `error_deg` 填现场验证的参考系位置和方向误差。提供 `fit_points` 和独立的 `validation_points`，每组至少三个不共线的点，每个点分别填写同一物理点在雷达参考系的 `reference_m: [x,y,z]` 和标定腰姿骨盆系的 `body_m: [x,y,z]`。若已经测得两坐标系的刚体变换，可用 `body_from_reference_rotation` 和 `reference_center_body_m` 代替该组的 `fit_points`。这些测量用于处理雷达与骨盆原点的偏移，以及腰旋转时两者的相对运动。
5. 在项目根目录运行以下命令。脚本用系统 Python 的 OpenCV 拟合光学系到骨盆系的刚体变换，并检查独立验证点。所有档案通过后原子写入本机运行目录。MCP 在定位请求时读取，无需重启机器人。

```bash
python3 vln_demo/scripts/fit_point_cameras.py measurements.json .runtime/button_camera_calibration.json
```

自定义路径可为 MCP 服务配置 `LONGAN_POINT_CALIBRATION`。也可使用已实测的 `body_from_optical_rotation`（3×3 行主序）、`optical_center_body_m` 替代拟合过程；文件使用 `version: 1`，仍须包括独立验证点。光学系为右、下、前，机身系为前、左、上。缺标定时工具返回 `camera_calibration_missing`，模型仍可通过多视角画面逐次对齐。

## 曝光时间的现场标定

手机和 Pocket 4 的 ROS 图像 `stamp_ns` 记录视频进入主机处理的 Unix 纳秒。无线传输、解码、缓存和曝光会引入延迟。把与机器人主机时钟同步、显示可辨认时间码的装置放进画面，测量同一帧的主机戳减时间码。也可以用光电传感器给画面中的闪光独立打戳。在正常分辨率、帧率、网络负载以及采集重连后反复测量。把读数、显示刷新延迟、曝光时间、时钟偏差、传输波动纳入实测上下界。采集模式变化后重新验证。

在同一测量文件顶层按图源填写 `timing_profiles`。每个档案提供 `id`、`frame_id`、`jpeg_size`、`delay_range_ms: [下限,上限]`、`measured_delays_ms`（毫秒，至少三次实测）。用上面的安装命令写入。只需要按压图像先后顺序时，可以仅安装时延档案。工具返回的 `exposure_earliest_ns`、`exposure_latest_ns` 是减去时延后得到的曝光区间（Unix 纳秒）。区间宽度与相机间延迟差允许时，才用多视角图像定位保持中的指尖。只安装时延档案时，三维定位会提示补空间标定。
