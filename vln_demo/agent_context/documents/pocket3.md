# Pocket 3

Pocket 3相机安装高度距地面约155厘米（1.55米），配备可转动的独立云台。云台便于转动，可以用于持续获取更加广泛的信息；按具体信息缺口选择方向，不固定扫视顺序或重复取图。

- 普通图640×360、高清图1280×720，均为1Hz；按细节需要选择，不要求先普通后高清，也不默认同时取两路。按帧时间、ok/fresh及实际可用性使用。
- 水平pan用于左右扫视。俯仰tilt抬头看更高、更远处，低头看近处地面；俯仰变化会改变画面中的地面范围。横滚roll使画面绕视线旋转、地平线倾斜，当前接口只读，不提供横滚写入。
- pan_deg/tilt_deg是设备绝对角，设备零角、角度符号不等于精确机身方向；实际画面变化须由观测核对。相机像素不是map目标坐标，安装高度也不构成精确外参标定。
- observe_pocket3_image / observe_pocket3_image_hd读取选定图像；observe_pocket3_state读取角度、变焦及实时可写范围。原生Codex分别用robot_observe的pocket3、pocket3_hd、camera_state来源。
- observe_pocket3_at或原生robot_camera同时指定绝对pan_deg和tilt_deg，resolution=low/hd/both，工具核对实时可写范围后转向、等待新图。使用工具回报的实际角度、稳定状态和帧时间，不用受理代替到位确认。
- set_pocket3_control设置单个pan_deg、tilt_deg、zoom_ratio或zoom_raw；控制前读取状态和实时可写范围。zoom_ratio采用已确认映射zoom_raw/100，非独立光学标定；横滚只读。
- 云台控制不移动机器人底盘。不并行下发相互冲突的相机控制；控制超时可能已生效，先读状态，再决定下一步，不盲目重发。新图时间应晚于控制issued_at_unix_ns。
