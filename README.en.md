# CamBold SDK

[简体中文](README.md) · **English**

CamBold SDK provides a C API for applications running on a computer or directly on the camera. Use it to read stereo images, IMU samples, depth and poses, and to control capture and mapping.

[SDK guide](https://camboldvision.github.io/docs/v1.0/#/en/chapter-2) · [On-device development](https://camboldvision.github.io/docs/v1.0/#/en/chapter-3) · [CamBold Viewer](https://github.com/camboldvision/cambold_viewer)

## Run your first example

1. Select **Code → Download ZIP** on this page. Extract the archive and rename the folder to `cambold_sdk`.
2. Connect the camera with a USB data cable. Close Viewer and any other applications using the camera.
3. Follow the [build instructions](https://camboldvision.github.io/docs/v1.0/#/en/chapter-2?id=bundled-sdk-example) to run [camera.c](examples/camera.c). The command in the guide captures 10 seconds of video and IMU data. The terminal displays the camera name and image timestamps.

## Usage notes

- Choose `USB` for applications running on your computer and `LOCAL` for applications running on the camera.
- When upgrading from an earlier SDK, update the headers and library together and rebuild your application.
- The SDK receives H.264 video by default. For older MJPEG cameras, enable [MJPEG compatibility](https://camboldvision.github.io/docs/v1.0/#/en/chapter-2?id=cb_video_open_ex).

[Save data to files](https://camboldvision.github.io/docs/v1.0/#/en/chapter-2?id=file-output-example) · [Connect multiple cameras](https://camboldvision.github.io/docs/v1.0/#/en/chapter-2?id=enumerate-and-open-devices-example) · [Version compatibility](https://camboldvision.github.io/docs/v1.0/#/en/chapter-2?id=version-and-license)

---

[Apache License 2.0](LICENSE) · [Third-party licenses](THIRD_PARTY.md)
