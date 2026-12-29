# CamBold SDK

**简体中文** · [English](README.en.md)

使用 CamBold SDK 的 C 接口，你可以在电脑或相机上读取双目图像、IMU 数据、深度和位姿，控制图像采集和建图。

[SDK 开发文档](https://camboldvision.github.io/docs/v1.0/#/chapter-2) · [板端应用开发](https://camboldvision.github.io/docs/v1.0/#/chapter-3) · [CamBold Viewer](https://github.com/camboldvision/cambold_viewer)

## 运行第一个示例

1. 在本页点击 **Code → Download ZIP**，解压后将目录命名为 `cambold_sdk`。
2. 用 USB 数据线连接相机，关闭 Viewer 和其他占用相机的程序。
3. 按[示例中的命令](https://camboldvision.github.io/docs/v1.0/#/chapter-2?id=sdk-自带示例)编译并运行 [camera.c](examples/camera.c)，采集 10 秒视频和 IMU 数据。终端会显示相机名称和图像时间戳。

## 使用注意事项

- 程序在电脑上运行时选择 `USB`，在相机上运行时选择 `LOCAL`。
- 从旧版 SDK 升级时，请同时更新头文件和库，重新编译应用。
- SDK 默认接收 H.264 视频。使用旧版 MJPEG 相机时，请按[视频接口说明](https://camboldvision.github.io/docs/v1.0/#/chapter-2?id=cb_video_open_ex)开启兼容模式。

[将数据保存到文件](https://camboldvision.github.io/docs/v1.0/#/chapter-2?id=文件输出示例) · [连接多台相机](https://camboldvision.github.io/docs/v1.0/#/chapter-2?id=多设备枚举与打开示例) · [版本兼容性](https://camboldvision.github.io/docs/v1.0/#/chapter-2?id=版本与许可)

---

[Apache License 2.0](LICENSE) · [第三方许可](THIRD_PARTY.md)
