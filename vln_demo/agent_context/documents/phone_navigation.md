# 手机定位与导航

地理地图、路线和地点坐标可结合手机功能、联网搜索、网页抓取及外部地图接口获取；实时定位以实际观测为准，坐标须核验来源。GPS为WGS84，手机路线/目标为GCJ02，均非雷达map；地理方向不是机身朝向，ETA不是动作时长。

- observe_phone_gps：真实GPS及质量，仅has_fix/fresh有效时使用；无fix坐标不可用，协方差未知不等于零误差。
- observe_phone_coarse_location：独立近似位置，按usable_for_visual_context、精度和年龄使用；只供语义参考，不冒充GPS或精确室内定位。
- observe_phone_navigation：只读路线、下一指引、距离/ETA，不启动应用或机器人。使用指引前须已发起导航；已有导航或核实未知请求可直接回读，核对目标ID及ok/fresh/navigable，不重复发起。
- set_phone_navigation_target：已核验GCJ02终点和最多8个有序途经点。start_navigation=true请求手机导航，默认false仅设目标。受理不代表已定位/算路。未知结果读手机状态，勿换ID重发。

Codex用robot_observe的gps/route/route_map/route_screen读取；核对target_request_id、destination、target_waypoints。图片ok/fresh与导航navigation_ok/navigable独立。NO_FIX表示无GPS定位，不能使用其坐标；无需排查或切换手机页面。robot_query只查机器人回执，robot_stop不清手机目标。

set_phone_navigation_view只改显示：zoom=0.125–8，1为级别16；offset_east_m/offset_north_m各±50000米，相对本次有效GCJ02位置，不累计。GPS优先，其次粗定位，无位置失败。source选route_map或route_screen；map_viewport返回实际视图和request_id，未知结果读同来源核对。地图图片不能用于robot_goal_pixel。
