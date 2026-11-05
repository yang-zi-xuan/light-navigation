# 最新手机安装包

使用 `phone-gps-helper-latest.apk`，包名 `org.robotworkspace.phonegps`，主入口为 `NavigationActivity`。

此文件与原工程最终签名的 `phone_gps/android-helper/build/phone-gps-helper.apk` 完全一致。不要使用该构建目录中更早的 `unsigned.apk`、`aligned.apk` 或 `classes.dex` 替代最终安装包。

版本以 `phone-gps-helper-latest.json` 中的 SHA-256 辨识。APK作为本地部署资产保留，不进入Git；源码与校验清单进入Git。此次只准备安装包，没有连接手机安装，也没有启动手机采集。
