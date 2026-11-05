# 手机相机

胸前约1.05米、近水平朝前；机位未精确标定，受安装和机身姿态影响。
`observe_phone_image`读640×360普通图；`observe_phone_image_hd`读1280×720同机位高清图，用于文字/小物体。按需直接选择，不要求普通后再高清。
按ok/fresh、stamp_ns、age_ms判断新鲜度。彩色图不是深度图，不精确推算目标距离。旧图用observe_phone_history或memory_read_image读取，时间保持原值。
