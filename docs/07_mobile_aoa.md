# 0.2 USB AOA 手机终端

配套 [lidar_scanner_mobile](https://github.com/Spaaaace-yyj/lidar_scanner_mobile) 是横屏 Flutter Android App，首个目标设备为小米14 / HyperOS3.0.307.0。手机只负责操作、预览，原算法与全部原始数据仍在Ubuntu。本次新增不会删除Qt/VTK、MCAP、完整PCD、Point-LIO分片或项目回放功能。

## 部署和模式切换

```bash
./scripts/install_dependencies.sh
./build.sh
./scripts/install_aoa_rules.sh
# 首次加入plugdev后注销重新登录，再拔插手机
./scripts/start_mobile_service.sh
```

手机APK构建/安装见 [手机仓库 Ubuntu/VSCode 指南](https://github.com/Spaaaace-yyj/lidar_scanner_mobile/blob/main/docs/BUILD_UBUNTU.md)。电脑通过python3-usb/libusb做AOA host，默认探测小米VID `2717`，以及实机出现的 `18d1:4e11`。不会对其他 Google USB 设备主动发送切换请求。切换后识别 `18d1:2d00/2d01`，仅接管配件接口0，保留可选的ADB接口1。其他手机可用 `--usb-vendor 0x厂商ID` 显式覆盖探测厂商列表，且需要相应udev权限。

## 手机停留在“连接你的扫描仪”

小米14在当前HyperOS下可能先枚举为 `18d1:4e11`；`lsusb` 对这个ID显示的旧名称“Google Inc. Nexus One”不代表手机型号识别错误。早期版本只探测 `2717`，会跳过该设备，既无AOA切换请求，也无手机配件授权提示。升级电脑后台并重新安装规则：

```bash
# 先关闭手机后台，等待当前项目保存完成
git pull
./build.sh
./scripts/install_aoa_rules.sh
# id -nG 已含 plugdev 则无需再次注销；拔下USB线
./scripts/start_mobile_service.sh
# 手机解锁、App前台，再接上USB数据线并确认配件授权
```

本次修复仅在电脑端，已有手机APK无需重编译。终端会依次报告发现 `18d1:4e11`（或 `2717:*`）、查询AOA协议、请求切换、识别 `18d1:2d00/2d01`、打开接口0、App握手完成；同一等待状态不会每次轮询都打印。日志同时写入后台应用日志。若只到“接口0已打开”后超时，检查手机是否已授权并打开App；若权限失败，检查规则安装、`id -nG` 和拔插是否完成。

仅显示 `backend ready` 代表后台已启动，不代表手机已连通。需要继续排查时保留从启动到重插USB后的完整 `[USB AOA]` 输出及新的 `lsusb` 输出。

| 模式 | 启动入口 | 控制端 |
|---|---|---|
| Qt桌面 | `./scripts/start_scanner.sh` / 原桌面图标 | 原Qt界面 |
| 手机 | `./scripts/start_mobile_service.sh` | 手机AOA App，电脑不启动Qt |

两个入口有每用户flock模式锁，即使传入不同项目根目录/socket也不能开两个实时后台。Qt连接时检查mode，手机模式IPC仅允许status探测。切换前先结束保存并关闭当前后台；不要通过改变runtime目录等方式绕过锁。

手机模式终端保持运行。Ctrl+C将通过既有Manager关闭流程结束保存并退出。手机菜单“退出手机界面”只断开手机；“关闭电脑后台”才显式保存并停止服务。

## 断线行为

- USB拔线、锁屏、App退出：AOA会话关闭，Manager、驱动、Point-LIO和录包继续；重新打开/接线后同步当前状态、项目和有界地图。原始保存不依赖USB。
- 雷达点云/IMU断联或Point-LIO/录包异常：沿用原规则，项目结束并保存已有数据；恢复设备后新建项目。
- 用户重启驱动：如果正扫描先终结项目，不能续扫旧项目。
- 响应丢失：手机不自动重复提交操作，以重连后的电脑状态判断是否执行。session IDs和最近响应缓存阻止旧会话指令执行。
- 电脑断电/进程崩溃：仍走既有项目崩溃恢复，不能声称手机断线机制能保护未落盘数据。

## 数据和显示

手机默认80k预览点、电脑预览4Hz，XYZI float32二进制分片、CRC校验、控制优先、有界最新预览队列；点云直接进入Android原生GLES，不在Dart中处理大量数组。预算约5.12MB/s payload。实际速率与FPS在手机显示，须真机验收，不能仅凭USB标称速度保证流畅。

Qt模式保持既有IPC JSON/Base64路径。所有map.pcd/capture/raw/trajectory不受手机抽样影响。手机项目“导出”复制到电脑默认`~/LidarScannerExports`，不下载到手机。手机PCD/项目回放依赖电脑在线读取归档；电脑Qt离线项目查看保持原功能。

手机新建、建图、结束保存、重命名、回收、导出、PCD/回放RPC复用同一ScannerManager。`files.list`仅列主目录和项目根目录下非隐藏文件夹/PCD，最多300项，跳过越界符号链接。需要其他位置文件时先在电脑移动到允许位置。

详细协议见 [USB_PROTOCOL.md](USB_PROTOCOL.md)，交互与硬件验收见手机仓库 docs/UX.md 与 docs/ACCEPTANCE.md。

## 缺少 USB 依赖时

从原来的 Qt 版本升级后，Git 更新不会自动安装新增的系统包。手机后台固定使用 `/usr/bin/python3`，请安装 Ubuntu 的 PyUSB 与 libusb：

```bash
sudo apt update
sudo apt install -y python3-usb libusb-1.0-0
/usr/bin/python3 -c "import usb.core; from usb.backend import libusb1; print(usb.core.__file__); assert libusb1.get_backend() is not None; print('USB runtime OK')"
```

`No module named 'usb'` 表示系统 Python 模块缺失；它与 USB 设备权限是不同阶段的问题。`id -nG` 已包含 `plugdev` 时，当前终端的组权限已经生效。安装后从当前终端重新运行 `./scripts/start_mobile_service.sh`。

手机模式会在创建项目管理器和 ROS 观察线程之前检查 PyUSB 与 libusb。缺依赖时直接退出并给出安装命令，避免只显示通用的 udev/数据线错误而保持后台运行。Qt 模式不进行此项检查。

如果更新了 Python 后台源码，先关闭服务，执行 `git pull` 和 `./build.sh` 更新安装目录，再重新启动。应用统一处理 Ctrl+C/终止信号，先保存项目再关闭 ROS，保留原生地图保存服务的可用性；外部上下文关闭引起的 `ExternalShutdownException` 由观察线程正常处理，其他执行异常仍会报告。

## 无雷达调试

```bash
./scripts/start_mobile_service.sh --demo --project-root /tmp/scanner-mobile-demo
```

这是**电脑合成数据经过真实AOA**的联调，仍需手机/USB，项目标为demo且不生成真实rosbag。手机`--dart-define=SCANNER_DEMO=true`则是独立界面演示，不经过AOA；两者作用不同。切换demo/live模式使用独立锁与socket，验收实际扫描时只使用live。

## 真机首轮验收

1. 记录底层Android/API与HyperOS、两个仓库SHA、USB线与`lsusb -t`速度。
2. 正反尝试同时启动Qt/手机模式，第二模式应拒绝且不干扰已有采集。
3. 真雷达建图，拔手机30秒、重连，active_project不变、归档持续增长。
4. 锁屏/后台/退出App后重新连接，状态恢复；若vendor内核旧I/O无法释放，按提示拔插USB。
5. 雷达断联后显示错误并终结项目，恢复后新建扫描。
6. 全屏手势/跟随，结束保存、PCD分片、完整项目回放和导出。
7. 80k点持续30分钟，记录实际FPS/响应延迟/内存，检查原始归档完整。

本次自动测试可验证协议和模拟断线、保存流程，无法代替小米14的AOA枚举、电源/角色、GPU和真实雷达精度实测。
