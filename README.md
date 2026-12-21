# CamBold SDK

**简体中文** | [English](README.en.md)

CamBold SDK 为电脑端和相机板端提供同一套 C API。应用包含 `cb_sdk.h`，链接
`CamBold::SDK`，即可控制相机并获取 JPEG、校正双目、IMU、同帧视差与颜色、SLAM 位姿和地图。
公开接口使用 `cb_*` 前缀，常量使用 `CB_*` 前缀。

## 目录

```text
cambold_sdk/
  include/             公共 C 头文件
  src/                 公共运行时、解码、USB 传输和视频接入
  src/local/           板端 socket、共享内存和终端实现
  src/slam/            SLAM 协议、客户端与增量地图缓存
  third_party/         随源码提供的依赖及其许可证
  cmake/               USB 依赖构建配置
  examples/camera.c    两端共用的 C 示例
```

SDK 目录可独立复制给用户，不需要桌面程序、板端算法源码或外部下载步骤。
SDK 实现使用 C11/C++17；公开头文件可由 C 或 C++ 编译器包含。CMake 会处理静态
链接的依赖。第三方许可证见 [THIRD_PARTY.md](THIRD_PARTY.md)。

## 引入工程

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_camera_app LANGUAGES C CXX)
set(CB_SDK_BACKEND USB CACHE STRING "") # Use LOCAL on the camera.
add_subdirectory(path/to/cambold_sdk sdk)
add_executable(my_camera_app main.c)
target_link_libraries(my_camera_app PRIVATE CamBold::SDK)
```

`CB_SDK_BACKEND` 选择传输实现：

| 配置 | 运行位置 | 控制、IMU、校正双目、视差和 SLAM | 原始图像 |
| --- | --- | --- | --- |
| `USB` | Windows、Linux、macOS 电脑 | USB bulk | UVC 原始 MJPEG：Windows Media Foundation；Linux/macOS libuvc + libusb |
| `LOCAL` | 相机内的 Linux 应用 | `/run/soc-camera/sdk.sock` | 采集服务共享内存中的同源 JPEG |

Windows/macOS 默认使用 USB，Linux AArch64 默认使用 LOCAL。Linux AArch64 电脑
作为外接主机时，显式选择 USB。LOCAL 需要安装本版本的 `stereo_imu_capture` 和
`soc-uvc-broker` 服务；仅更换应用程序不能为旧采集服务增加本地控制入口。

SDK 的构建目录由调用方指定。通过 `cross_compile` 构建时，可执行文件仍输出到
`cross_compile/bin`。SDK 本身不设置全局编译器、交叉库路径或可执行文件目录。

## 编译示例

电脑端（示例使用 Ninja；先准备本机 C/C++ 编译器）：

```sh
cmake -S cambold_sdk -B build/usb -G Ninja -DCB_SDK_BACKEND=USB -DCB_SDK_BUILD_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/usb
```

板端使用本机 AArch64 交叉工具链构建。也可将 SDK 复制到相机后使用板端编译器：

```sh
cmake -S cambold_sdk -B build/local -G Ninja -DCMAKE_TOOLCHAIN_FILE=/path/to/aarch64-toolchain.cmake -DCB_SDK_BACKEND=LOCAL -DCB_SDK_BUILD_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/local
```

示例参数依次为运行秒数、开启 IMU、开启原始视频、开启深度、校正双目格式（0 关闭，1 灰度，3 RGB）。最后一条命令采集校正双目灰度图和 IMU。

```sh
cb_camera_example 10 1 1 0
cb_camera_example 10 0 1 1
cb_camera_example 10 1 0 0 1
```

不传运行秒数时，按 Ctrl+C 退出。程序打印真实设备名、支持的帧率、数据尺寸、源
时间戳和曝光时长。开启深度前请准备设备标定和模型。示例不修改投影模式或焦距；
开启深度可能按当前模式上限降低并保存相机帧率。

### macOS USB 权限

macOS 的 UVC 原始视频采集需要管理员权限。请使用 sudo 启动调用 SDK 的程序：

```sh
sudo ./build/usb/examples/cb_camera_example 10 1 1 0
```

SDK 通过 libuvc/libusb 接收 UVC 原始 MJPEG，解析 SCAM APP1 中的板端时间戳、
帧序号和曝光参数。`cb_video_start` 收到带有效时间戳的首帧后返回成功；无帧或
元数据无效时返回具体错误。

macOS 的驱动捕获作用于整个复合 USB 设备。捕获期间，MTP、系统相机应用和用户 ACM
等系统驱动接口可能暂时不可用；最后释放设备时可能发生一次 USB 重新枚举。请先关闭
其他占用相机的应用。

权限和设备捕获行为参见 [libusb 官方讨论](https://github.com/libusb/libusb/issues/1014) 与
[Apple USB 捕获说明](https://developer.apple.com/documentation/iousbhost/iousbhostobjectinitoptions/devicecapture)。

## 接口和数据约定

1. 将 `cb_config` 清零，设置回调和 `user`，调用 `cb_open()`。
2. 等待连接事件或 `cb_connected()`。打开成功表示异步工作线程已启动。
3. 用 `cb_next_request_id()` 分配请求号，提交设置请求。
4. 用 `CB_EVENT_RESULT` 的同一请求号判断设备执行结果；返回 0 仅表示请求已排队。
5. 应用退出时调用 `cb_video_close()` 和 `cb_close()`。

| 功能 | 主要接口 |
| --- | --- |
| 版本与枚举 | `cb_sdk_version`、`cb_sdk_version_numbers`、`cb_enumerate_devices`、`cb_open_ex` |
| 名称和连接 | `cb_get_device_name`、`cb_get_device_id`、`cb_get_device_serial`、`cb_get_device_info`、`cb_connected`、`cb_refresh_connection` |
| 参数和能力 | `cb_request_device_config`、`cb_decode_device_config`、`cb_set_frame_rate` |
| JPEG | `cb_video_open`、`cb_video_open_ex`、`cb_video_start/stop/close`、`cb_video_frame` 回调 |
| IMU | `cb_set_imu_output`、`CB_EVENT_IMU_BATCH`、`cb_decode_imu_batch` |
| 极线校正双目 | `cb_set_rectified_stereo`、`cb_get_rectified_stereo`、`cb_decode_rectified_stereo` |
| 深度和颜色 | `cb_set_disparity_enabled`、`cb_get_disparity` |
| 视差过滤 | `cb_set_disparity_filter_enabled`，通过 `CB_STEREO_FILTER_SUPPORTED/ENABLED` 查询支持情况与状态 |
| 投影和三维坐标 | `cb_set_disparity_config_v2`、`cb_set_disparity_config_ex`、`cb_disparity_to_point` |
| SLAM | `cb_slam_start/stop`、`cb_slam_start_with_hfnet`、`cb_slam_set_processing`、`cb_slam_set_elevator`、`cb_slam_get_pose`、`cb_slam_poll_json` |
| 相机标定 | `cb_calibration_command`、`cb_get_calibration_status`、`cb_get_calibration_preview`、`cb_request_calibration_report` |
| 字节流透传 | `cb_passthrough_open`、`cb_passthrough_read`、`cb_passthrough_write`、`cb_passthrough_close` |
| 系统与终端 | `cb_request_metrics`、`cb_debug_open/read/write/close` |

SLAM 连接就绪后，使用以下调用启动 CPU 特征模式。

```c
cb_slam_options options = {"office_orb", CB_SLAM_NEW, 0};
int rc = cb_slam_start_with_hfnet(host, &options, 0);
```

末参为 0 时，SLAM 在 CPU 上运行 FAST、LK 光流和 ORB 词袋检索。稠密重建和独立的深度预览仍可能占用 NPU。末参为 1 与原接口 `cb_slam_start` 等效。只在启动时选择，续图和纯定位须与原地图一致。旧服务缺少 `start_fast_orb` 能力时，CPU 模式返回 `-ENOTSUP`。

返回 0 表示已提交请求。通过 `cb_slam_poll_json` 查看 `state.feature_mode`（`hfnet` 或 `fast_orb`）、`state.feature_profile` 和最终状态。出错时读取 `state.error_code`、`state.last_error` 和 `state.last_result.message`。板端服务与采集服务均需更新以获得具体错误原因。

图像、IMU、深度和位姿使用板端 `CLOCK_MONOTONIC` 纳秒时间戳。图像时间为曝光
中点；深度及同帧 RGB 使用源图像时间，不使用推理完成或主机收到时间。视差为
FP16 位模式，颜色为 RGB565；`cb_get_disparity` 原子地复制同一帧的两个平面。
针孔和圆柱模式的三维计算统一调用 `cb_disparity_to_point`。

视差过滤可在推理期间切换，过滤右目视野外及遮挡区域。开关只保存在板端内存中，
重启后默认开启，不写入 EEPROM；关闭再开启深度预览不会重置开关。

SLAM 完成初始化后，位姿按 IMU 的 200 Hz 采样节奏更新，USB 和 LOCAL 后端默认
均订阅 200 Hz。`cb_slam_get_pose()` 返回最新有效位姿；需要按此频率读取时，应在
独立线程中轮询，并用 `timestamp_monotonic_ns` 区分样本。界面绘制频率独立于接收频率。

回调数据只在回调返回前有效。视频、控制和深度回调可能并发；将耗时处理交给应用
线程，并自行保护共享状态。禁止在回调中关闭 SDK 或同步等待另一回调。JSON 返回
的内存使用 `cb_slam_free_json` 释放；其他输出缓冲由调用方管理。

负数返回值遵循 `-errno`；`-EAGAIN` 表示暂无新数据，`-ENOSPC` 表示缓冲不足。
标定和模型错误分别为 `CB_STEREO_CALIBRATION_ERROR`、`CB_STEREO_MODEL_ERROR`。
断开后 SDK 自动重连；设置命令不自动重放，应用收到新连接事件后按需重新订阅。
USB 后台每两秒发送心跳。应用异常退出或拔线后，服务在十秒无请求时释放该 USB
连接的订阅与 SLAM 通信会话；本地连接在 socket 断开后释放。释放通信会话不会删除
地图，也不会向 SLAM 算法发送停止命令。

SDK 也可通过 `cmake --install build/usb --prefix /path/to/sdk` 安装。使用已安装库时，
设置 `CMAKE_PREFIX_PATH`，然后调用 `find_package(CamBoldSDK CONFIG REQUIRED)` 并链接
`CamBold::SDK`。安装库对应构建时选择的平台与后端；跨平台分发请提供本目录源码。

### 获取极线校正后的左右图像

SDK 1.2 起，USB 和 LOCAL 均可订阅相机当前配置的校正双目图像。需要有效的相机标定及支持 `CB_CAP_RECTIFIED_STEREO` 的采集服务。单独订阅不会开启深度推理、板端 SLAM 或 UVC。切换双目几何配置前请先停止订阅。

1. 连接后调用 `cb_set_rectified_stereo(camera, CB_RECTIFIED_GRAY8, id)`。彩色图用 `CB_RECTIFIED_RGB24`。旧固件返回 `-ENOTSUP`。请求入队后，检查同一请求号的 `CB_EVENT_RESULT`。
2. 轮询时调用 `cb_get_rectified_stereo(camera, after_id, &info, left, left_capacity, right, right_capacity)`。首次将 `after_id` 和容量置零，左右缓冲区传空指针。`-EAGAIN` 表示暂无新帧。`-ENOSPC` 会填入 `info` 并保留两个缓冲区原内容。按 `info.eye_bytes` 为每眼分配空间后重试。成功后用 `info.frame_id` 作为下一次的 `after_id`，重连或重新订阅时清零。
3. 也可以在 `CB_EVENT_RECTIFIED_STEREO` 中调用 `cb_decode_rectified_stereo(event->payload, event->payload_size, &info, &left, &right)` 直接读取两块只读像素。指针仅在事件处理期间有效，跨线程使用前请复制数据。
4. 调用 `cb_set_rectified_stereo(camera, CB_RECTIFIED_OFF, id)` 关闭当前连接的订阅。

`cb_rectified_stereo` 描述同一对图像。每眼尺寸为 `width × height`，每行 `stride` 字节，RGB24 按 R、G、B 交错存放。`timestamp_monotonic_ns` 是左目曝光中点，与 IMU 使用同一时钟。投影、内参、基线（米）和从各校正相机到 IMU 的行主序 4×4 变换随帧返回。示例见 [camera.c](examples/camera.c)。

## 板端标定任务

USB 和 LOCAL 后端使用同一组 `cb_calibration_*` 接口，需要固件提供
`CB_CAP_CALIBRATION` 能力。旧固件返回 `-ENOTSUP`。

在标定模式下，旧接口的 `CB_CALIBRATION_START_CAMERA` 继续使用 Triple Sphere 和 AprilGrid。新接口 `cb_calibration_start_camera()` 在同一条启动命令中指定模型与标定板。两项可独立选择，启动后保持不变。KB4 或 ChArUco 需要设备上报 `CB_CAP_KB4_CHARUCO`。下例的 `square_metres` 为实际测量的方格边长，不含单位换算。

```c
cb_camera_calibration_options o = {0};
o.struct_size = sizeof(o);
o.camera_model = CB_CALIBRATION_KB4;
o.target_type = CB_TARGET_CHARUCO;
o.rows = 40;
o.cols = 50;
o.size_metres = square_metres;
int rc = cb_calibration_start_camera(host, &o, request_id);
```

ChArUco 使用 `DICT_7X7_1000`，行列数为整板方格数，包含最外圈。奇数列时应显式设置 `charuco_layout`，左上角为纯黑格选 `CB_CHARUCO_TOP_LEFT_BLACK`，为带标记白格选 `CB_CHARUCO_TOP_LEFT_MARKER`。偶数列可用 `CB_CHARUCO_AUTO`。AprilGrid 使用 `CB_TARGET_APRILGRID`，尺寸为黑框边长，另填 `tag_spacing`。两种启动方式均用相同的状态事件和求解命令。

`cb_calibration_command()` 是异步请求。返回 0 表示已排队，应用应等待
`CB_EVENT_CALIBRATION_STATUS` 中相同 `request_id` 的 JSON 回复，并检查 `ok/error`。
无请求号的事件是周期状态，包含 `version=1`、`task`、`phase`、`step`、
`hardware_ready`、`quiet_elapsed_s`、`remaining_s`、`coverage_percent`、
`iteration/max_iterations`、`cost` 和 `heartbeat_ns` 等字段。
`cb_get_calibration_status()` 复制最近状态，尚未收到状态时返回 `{}`。

正常流程为 `ENTER` → 等待 `hardware_ready` → `START_IMU` 或 `START_CAMERA` →
`SOLVE` → 等待 `task=completed` → `LEAVE`。使用 `CANCEL` 取消采集或求解，
收到完成/取消状态后再 `LEAVE`；文件写入与回读阶段不接受取消。
`START_CAMERA` 需要填写 `cb_calibration_options` 中实际标定板参数，并要求共享
YAML 中已有有效 IMU 噪声。`START_IMU` 需要连续静置至少 7200 秒才可 `SOLVE`。

标定模式暂停普通 IMU、深度和 SLAM 的 bulk 数据，原始 UVC 预览保持可用。
临时 30fps 配置在 `LEAVE` 后恢复。应用应先停止正在进行的录制和 SLAM；
切换页面或 SDK 断线不会取消板端标定任务，重新连接后先查询状态。

标定预览通过 `CB_EVENT_CALIBRATION_PREVIEW` 或
`cb_get_calibration_preview()` 获取。事件 payload 的前 32 字节为小端元数据：
`version/width/height/camera_count`（各 4 字节），随后为 `sequence/timestamp_ns`
（各 8 字节），其后为 JPEG。Getter 单独填充 `cb_calibration_preview` 并复制 JPEG。
预览包含两目原始画面和历史角点覆盖，标定计算使用原始分辨率坐标。
预览回调与控制回调可能并发，耗时图像处理应交给应用自己的线程。

`cb_request_calibration_report()` 异步读取报告，不要求 `ENTER`，USB 和 LOCAL 行为相同。
类型为 `CB_CALIBRATION_REPORT_CURRENT`（当前 YAML）、`CB_CALIBRATION_REPORT_JOINT`
（双目与相机–IMU）或 `CB_CALIBRATION_REPORT_IMU`（静态噪声）。相同请求号的
`CB_EVENT_CALIBRATION_STATUS` 回复包含 `ok/error`；成功时包含：

```json
{"ok":true,"report_chunk":{"kind":"joint","revision":123,"offset":0,"total":20000,"data":"..."}}
```

首次传入 `revision=0, offset=0`，后续携带返回的 `revision` 与累计数据长度。
每片最多 8192 字节，报告最多 2 MiB。`data` 为 ASCII JSON 文本片段，中文用 JSON 转义表示。
按 `offset` 顺序拼接到 `total`，验证整个 ASCII 文本的 FNV-1a-32 等于 `revision` 后，
再解析为 JSON。报告变化或连接中断时从零重新读取。分片回复不会替换周期状态缓存。

当前参数随请求读取 YAML；两种详细报告由对应阶段完成后分别持久化，包含当时的 YAML 快照。
报告字段 `version=1`，`kind=current/joint/imu`。联合报告的误差统计和图表统一使用最终保留角点。历史 YAML 不含误差曲线，尚未生成详细报告时
请求会返回明确错误。状态的 `reports.current/joint/imu` 可用于判断文件是否存在。

## 双向透传

SDK 1.3 在既有 USB 或 LOCAL 连接上提供一条独立的有序字节流。使用同一个 `cb_t` 即可同时采集图像和 IMU。无需串口号、额外的 USB 接口或网络连接。相机采集服务需支持 `CB_CAP_PASSTHROUGH`。连接成功后，在 SDK 事件回调以外的线程调用以下接口。

| 调用 | 行为 |
| --- | --- |
| `cb_passthrough_open(camera, timeout_ms)` | 为当前连接建立透传流，成功返回 0。重复打开返回 `-EBUSY`，固件不支持返回 `-ENOTSUP`，板端服务不可用返回 `-ECONNREFUSED` |
| `cb_passthrough_write(camera, data, size, timeout_ms)` | 返回板端套接字接收的字节数。可能短写，每次最多 4096 字节。超时返回 `-ETIMEDOUT` 并使流失效。此时交付状态未知，需重新建立会话 |
| `cb_passthrough_read(camera, data, capacity, timeout_ms)` | 返回实际读到的字节数，读超时返回 0，未取完的数据留到下一次读。超时设为 0 可轮询 |
| `cb_passthrough_close(camera)` | 关闭当前流并唤醒等待的读写线程。成功返回 0。可再次打开，其他数据流保持运行 |

打开和写入使用正数毫秒超时。负值为错误码。同一时刻支持一个读者和一个写者，调用者负责处理短读、短写和消息边界。断线后需重新打开。释放相机前请先关闭透传并等待调用线程退出。

采集服务将每条流转接到板端固定的 Unix 流套接字 `/run/cambold-passthrough/stream.sock`，应用无法通过 SDK 指定其他系统路径。板端服务定义传输内容、身份认证和权限。本项目将此端点用于 SE02 授权，ACM 保持可供用户使用。

## 多应用使用

板端本地连接各自维护 IMU、深度订阅和帧缓存。关闭一个本地连接只释放该连接的
需求；采集服务保留 USB 或其他本地连接仍需要的功能。视频订阅由 broker 单独管理。
帧率、投影和焦距属于全设备配置，修改会影响全部应用。

同一时刻由一个 SDK 连接控制 SLAM 会话和地图增量同步。其他连接可继续使用相机、
IMU 和深度；其 SLAM 会话在当前控制连接释放后重试。USB 后端在稠密 SLAM 开启时
自动关闭本连接的 IMU 上传，运行期间开启请求返回 `-EBUSY`；停止或失败后解除限制，
不自动恢复上传。LOCAL 后端没有此限制，可同时接收稠密地图和 IMU。算法内部 IMU
持续运行，其他本地连接的 IMU 订阅不受 USB 策略影响。稀疏 SLAM 与独立深度预览
可同时使用。

`state.capabilities` 包含 `runtime_map_mode` 时，运行中可调用
`cb_slam_set_map_mode(camera, CB_SLAM_LOCALIZATION)` 冻结当前地图，或传
`CB_SLAM_RESUME` 继续建图。切换保留 VIO、地图名、`run_id` 和 `epoch`。
新地图需先生成关键帧。加载已有地图后，续图需等重定位成功才写入原库。
返回 0 表示已排队。检查 `state.last_result`，并等待 `map_mode_pending` 清除、
`map_mode` 与目标一致。切到纯定位会保留已建内容。换图或重新建图需先停止。

当 `state.capabilities` 包含 `runtime_map_save` 且 `state.map_pending_save` 为真时，
调用 `cb_slam_save_map(camera)` 可保存当前地图，SLAM 持续运行，模式不变。
返回 0 表示已排队。`state.map_saving` 表示正在保存。查看 `state.last_result`
中 `SAVE_MAP` 的结果，成功后 `state.map_save_count` 加一，地图列表自动刷新。
新数据可立即使 `map_pending_save` 再次变为真。后续保存继续写同一文件，
正常调用 `cb_slam_stop(camera)` 仍会保存剩余更新。

`cb_slam_set_processing(camera, backend_enabled, dense_reconstruction)` 在空闲时设置
下次启动的选项，在运行中切换处理模式。关闭后端时自动关闭稠密重建，前端位姿
继续输出；再次开启后端会继续使用已有地图。调用成功表示命令已排队，完成结果
及实际的 `backend_enabled`、`dense_reconstruction`、`processing_options_pending`
由 SLAM JSON 返回。稠密重建仅处理开启后的新帧，不补算稀疏阶段未保存的深度。

电梯运动估计默认关闭，无配置文件开关。调用 `cb_slam_set_elevator(camera, 1)`
开启，传入 `0` 关闭；空闲时设置下次启动的状态，运行中在帧边界生效，无需重启
SLAM。关闭时保留已估计的世界位置与速度，并恢复普通定位和建图；再次开启会重新
积累启停检测证据。调用返回 `0` 表示已排队，实际状态与切换进度通过 SLAM JSON 的
`elevator_enabled`、`elevator_options_pending` 和操作完成结果确认。

## 从旧接口迁移

原 `host_sdk_app` 改名为 `cambold_viewer`，原 SDK 源码已迁入本目录。新应用包含
`cb_sdk.h`，链接 `CamBold::SDK`。旧 `sc_host_*` 接口改为 `cb_*`，原
`sc_host_uvc_*` 接口改为传输无关的 `cb_video_*`，原 `SC_HOST_*` 常量改为 `CB_*`。
不保留旧符号的别名。请同步更新头文件和库，并重新编译调用方。设备的 USB 协议
编号、JPEG 元数据标识和数据单位保持兼容。

`camera_client`、`camera_ipc`、`stereo_local` 属于采集与算法之间的内部 IPC。
它们仍供现有算法使用，不属于公开 SDK 的稳定 API。

## 许可

CamBold SDK 的第一方代码使用 [Apache License 2.0](LICENSE)，版权归
CamBold contributors 所有。第三方代码保留各自的许可与版权声明，详见
[THIRD_PARTY.md](THIRD_PARTY.md)。

### 设备能力与动态缓冲区

分辨率、帧率和模式由板端上报并校验，SDK 不再保存尺寸上限或帧率白名单。调用 `cb_decode_stereo_status()` 获取 `mode_count`，再用 `cb_decode_stereo_modes()` 读取模式列表；帧率列表使用 `cb_decode_frame_rates()`。列表由调用者分配，可传入空指针查询数量（返回 `-ENOSPC`）。视差缓冲区按 `cb_get_disparity()` 返回的宽高分配。

此次更新移除了 `cb_stereo_status.modes` 和 `cb_device_config.frame_rates` 固定数组，需按新接口重新编译应用。完整示例见 `examples/camera.c` 和 Wiki 第二章。

### 板端极线校验

设备上报 `CB_CAP_EPIPOLAR_VALIDATION` 后，可通过 `cb_epipolar_command()` 启动、暂停、恢复、清空或停止极线校验。启动前停止深度推理、SLAM 和标定任务；填写 `cb_epipolar_options` 的 `struct_size`、标签行列数和间距比，使用与联合标定相同的 AprilGrid。ChArUco 则设置 `target_type = CB_TARGET_CHARUCO`，`tag_rows` 和 `tag_cols` 填方格数，`charuco_layout` 与联合标定相同，忽略间距。无需进入标定模式或提供物理尺寸。

设备上报 `CB_CAP_EPIPOLAR_CHESSBOARD` 时，极线校验还可用 `CB_TARGET_CHESSBOARD`。将 `cb_epipolar_options` 清零，填写 `struct_size` 和 `target_type`，用 `tag_rows`、`tag_cols` 指定内角点行数和列数。例如 7 行 × 10 列方格填写 6、9。任一侧未完整检测到 54 个内角点时，该帧不参与误差统计。AprilGrid 和 ChArUco 可局部入镜，使用两眼共有的角点编号。

每隔约 2 秒发送 `CB_EPIPOLAR_STATUS` 续期。任务使用临时 30Hz 采集租约，停止后恢复原采集帧率，不写入 EEPROM；15 秒未续期时自动释放。命令回复通过 `CB_EVENT_CALIBRATION_STATUS` 返回，带有 `channel: "epipolar"` 和原请求编号。`cb_get_calibration_status()` 中的 `epipolar` 对象提供运行状态和错误。

`cb_get_epipolar_preview()` 一次复制同一帧的双目 JPEG 和 JSON。传入空缓冲区可查询两者所需大小，JSON 大小包含末尾空字符；缓冲区不足返回 `-ENOSPC`，没有更新返回 `-EAGAIN`。`points` 的元素为 `[id,xL,yL,xR,yR,yL-yR]`；`grids` 分别保存左右图的网格，每格为 `[样本数,有符号平均误差,平均绝对误差,RMS,最大绝对误差]`。坐标和误差使用未旋转矫正图的像素单位，零样本网格表示未观测。事件模式可订阅 `CB_EVENT_EPIPOLAR_PREVIEW`，其负载为版本 2 的完整帧包。

### 多设备枚举与 v1.1 扩展接口

SDK 1.1.0 保持对 1.0.0 C API 的完全向后兼容，并新增以下可扩展接口（所有扩展结构体均通过 `struct_size` 进行版本和尺寸校验）：

- **版本查询**：`cb_sdk_version()` 与 `cb_sdk_version_numbers()` 返回当前运行时 SDK 版本。
- **多设备枚举与定向打开**：调用 `cb_enumerate_devices()` 枚举当前可用的 USB 或 LOCAL 设备（包含 `device_id`、序列号、产品名、VID/PID、USB 位置及能力标记）。通过 `cb_open_ex()` 传入 `device_id`（或自定义 VID/PID）绑定目标相机；多台相机同时接入且未指定 `device_id` 时返回错误提示显式选择。
- **视频与控制绑定**：调用 `cb_video_open_ex()` 并关联 `options.host`（或显式指定 `device_id` / 期望分辨率），自动绑定同一台设备的 UVC/本地视频流。
- **设备能力查询**：连接后调用 `cb_get_device_id()`、`cb_get_device_serial()` 与 `cb_get_device_info()` 获取设备标识、协议版本、能力位、IMU ODR 及视频默认参数。
- **可扩展深度配置**：`cb_set_disparity_config_v2()` 通过 `field_mask` 支持按字段增量更新（投影模式、模型、焦距、过滤开关等）；若板端支持 `CB_CAP_EXTENSIBLE_STEREO_CONFIG` 则使用 v2 载荷，否则自动降级为 1.0 兼容协议。
