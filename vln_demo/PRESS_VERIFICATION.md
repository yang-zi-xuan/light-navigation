# 按键验收

模拟面板可用图像确认食指是否对准，在目标键接独立开关可以记录它是否被触发。相机的 `stamp_ns` 是视频到达主机的时间。要把画面中的动作归到本次按压或撤回，需先为实际图源、分辨率及采集通路测量视频延时范围。[相机标定与延时测量](POINT_LOCALIZATION.md)

## 可选的按键开关

1. 将实际按键接为 Linux 输入设备的 `EV_KEY`。在现场按下并松开该键，核实专用设备的稳定路径和键码。运行导航 MCP 的用户需能读取该设备。
2. 创建 JSON 映射文件，用面板上的实际键标作为键名。例如下例表示键标 `5` 映射到键码 `6`，请用实测路径和键码替换。

   ```json
   {"5": {"device": "/dev/input/by-id/实际设备-event-kbd", "key_code": 6}}
   ```

3. 在导航 MCP 进程的环境中设置 `LONGAN_PANEL_SWITCH_CONFIG` 为该文件的绝对路径，然后重新连接导航 MCP。模型拍摄按前、按住、撤回三张同源图，每次 `robot_observe` 均传 `press_target_label="5"`。开关状态随图采样，模型可在主机收图后 30 秒内标注并调用 `robot_check_press`。若省略该取图参数，须在收图后 3 秒内调用才能补采开关。核对各阶段 `switch.available=true`，以及 `switch.pressed` 依次为 `false`、`true`、`false`。

按前必须先建立基线，再发送按压指令。按住和撤回都使用各自已完成的同侧手臂回执。工具核对两条回执的实测掌心位置至少相差 2 毫米。模型在撤回图上核对指尖是否已离开键面。按住画面时序经核实、指尖对准且开关由松开变为按下时，返回 `contact_confirmed=true`。若按住回执为 `image_timing_verified=false`，图像仅支持判断指尖是否对准。`switch_activated=true` 仍可确认独立目标开关被触发，此时 `contact_confirmed=null`。撤回后 `switch_release_observed=true` 表示目标开关已复位。[模型按键操作步骤](agent_harness/navigation_instructions.md#按面板上的按键)

## 纸面形变

在键旁选一处可始终看见的高对比纹理，在同平面的刚性底板上选围绕它的四处独立纹理。保持机位与焦距，取证时让手指避开这些参考。在按前图的 `tracking.mark_px`、`tracking.references_px` 填对应原图像素。只有按前、按住和撤回三张图的时序均有依据，且按住时局部纹理移动、撤回时回到原位，工具才报告 `aligned_with_reversible_panel_motion`。这个结果支持“已对准并观察到面板回弹”。单幅指尖重合或手指电流读数只能作为辅助观测。
