# 部署与开发说明

## 目标平台与依赖

正式目标为 Ubuntu 22.04、ROS 2 Humble、系统 Python 3.10、Qt5.15、VTK9、PCL / Eigen，优先 x86_64；仓库带有 arm64 Livox SDK，但 ARM 构建、驱动和 OpenGL 性能尚需设备验证。需图形桌面、可用 OpenGL 3.2+ 驱动及有线雷达网口。现有第三方包随仓库保留，不需要另外克隆同名 livox_ros_driver2。

先按 [ROS 官方 Debian 包安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 安装 Humble。然后在仓库运行：

~~~bash
./scripts/install_dependencies.sh
./build.sh
./scripts/install_desktop.sh
./scripts/start_scanner.sh
~~~

依赖脚本仅在执行时调用 sudo apt，不自动修改网络或删除既有工程。构建和启动脚本在自身子进程中隔离 Conda / venv 的 Python 路径和旧 ROS 工作空间，统一使用系统 Python 3.10；父终端的 vision 等环境不受影响，ROS_DOMAIN_ID 等运行设置仍会继承。CMake 的 Python3_EXECUTABLE / PYTHON_EXECUTABLE 也显式固定，不能仅靠调整 PATH 避免选中 Conda Python。默认限制一个编译任务，减少 Point-LIO / PCL 模板编译峰值内存；有足够内存时可自行设置 MAKEFLAGS 和 CMAKE_BUILD_PARALLEL_LEVEL。

### 修复 Python 3.8 / 3.10 消息类型支持不匹配

若提示 `Could not import 'rosidl_typesupport_c' for package 'livox_ros_driver2'`，且消息包路径位于 `install/.../lib/python3.8/site-packages`，说明旧消息扩展与系统后台 Python 3.10 不一致。先关闭扫描仪，再在仓库执行：

~~~bash
git pull --ff-only
./build.sh --fresh
./scripts/start_scanner.sh
~~~

`--fresh` 将旧 build / install / log 移到 `build-backups/时间戳/` 后全量重建，不删除原件。正常运行 build.sh 也会检测旧 Python 目录、扩展 ABI 和 CMake 缓存中的非系统 Python，发现不一致时自动备份重建。备份目录带 COLCON_IGNORE，防止旧包被再次发现；项目目录不参与这次迁移。备份确认无用后可手动清理。

构建完成后会实际导入官方 Livox Python 消息扩展，失败时构建脚本返回失败并打印完整异常，避免出现“编译成功但后台无法订阅”的情况。需单独诊断时可执行：

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
/usr/bin/python3 scripts/check_ros_interfaces.py
~~~

若直接使用 colcon，需要自行保证系统 Python 与生成扩展的 ABI 一致；本仓库推荐统一使用 ./build.sh。启动脚本只加载 Humble 和本仓库 local_setup，不重放旧 install/setup 中记录的其他工作空间链。

桌面入口指向当前仓库的启动脚本。移动仓库或重新部署后重新执行 install_desktop.sh。退出时要等待界面完成保存；卸载桌面入口可删除 `~/.local/share/applications/lidar-scanner.desktop`，用户项目不会随源码删除。

## 网络和传感器配置

在 Ubuntu 网络设置中给雷达网口设置静态 IPv4，与雷达同网段且地址不同。确认设备数据接收地址与本机网卡一致。默认示例为雷达 `192.168.1.10`、电脑 `192.168.1.20`，实际以你的设备配置为准。

UI 的“写入接收地址”对应社区驱动 configure_dest；默认 false，保留现有设备网络配置。不要同时运行其他监听同一端口的雷达驱动。软件只管理自身子进程，对外部 ROS 实例不会全局终止。可由部署人员在启动环境设置独立 ROS_DOMAIN_ID，所有被管理进程自动继承。

系统设置文件为 `~/.config/lidar_scanner/settings.json`，首次保存设置时创建；默认项见 `src/scanner_backend/config/defaults.json`。高级话题、坐标系、存储插件、超时等需退出软件后编辑，再重新启动。GUI 提供 IP、工程目录、Point-LIO YAML 路径和预览参数。

Point-LIO 配置留空时使用随包安装的 `point_lio/config/mid360.yaml`。更换算法 YAML 时须保留 `laserMapping: ros__parameters:` ROS 2 层级，并使用现有斜杠参数名。实际配置与覆盖参数会复制到每个项目；不要拿上游 ROS 1 launch / YAML 直接替换 ROS 2 入口。

首次实机需校核 Agras 输出的 IMU 加速度单位、角速度单位、逐点时间单位、雷达 / IMU 时间同步、外参和重力方向。官方消息类型兼容只解决 DDS 类型问题，不代表物理量和时间语义已正确。导航地图质量以现场验收为准。

## 磁盘预算

默认 bag 同时录原始 LiDAR / IMU、注册云、完整 Odometry、TF、Path，另有输出归档、完整 PCD 和原生 PCD，存储增长显著大于单独一份地图。记录速率由实际雷达、算法输出和 bag 格式决定，先做 5 分钟样本估算任务容量。

后台每两秒检查最低剩余 1 GiB，仅作为提前停止阈值。停止时流式生成 map.pcd 仍需约 `capture/clouds.bin` 等量的额外空间；大型任务应预留远大于这一阈值的空间，可在高级配置提高 minimum_free_bytes。空间耗尽后会报告保存不完整并保留归档原件，释放空间后重启恢复。map.pcd 并非去重后的压缩地图。

默认 MCAP；如果安装环境不提供 MCAP 插件，先安装 `ros-humble-rosbag2-storage-mcap`，或退出软件后在设置文件将 bag_storage 改成 sqlite3。不能在同一个项目采集中途切换格式。

若录包启动时退出码为 2，查看界面显示的原始错误及该项目 `logs/recorder.log`。`invalid choice: 'mcap'` 表示本机未注册 MCAP 写入插件，可由部署人员执行 `sudo apt-get install ros-humble-rosbag2-storage-mcap`。`unrecognized arguments: --node-name` 表示旧版 rosbag2 不支持该可选参数；新版扫描仪已移除此参数，只使用早期 Humble 也提供的基本录包选项。退出码本身不能区分这两种原因。

修复环境并重新打开软件后，新建项目扫描；已中断项目保持原记录，不续接。后台会在子进程日志记录实际命令，录包快速退出时先等待日志读取线程结束，再将错误末尾与完整日志路径显示到界面。

## 开发和验证

~~~bash
./scripts/test_backend.sh
source install/setup.bash
ros2 run scanner_ui scanner_ui --demo --smoke-test /tmp/scanner-ui.png
# 无显示器测试（另安装 xvfb xauth）：
LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a -s '-screen 0 1600x1000x24' \
  ros2 run scanner_ui scanner_ui --demo --smoke-test /tmp/scanner-ui.png
~~~

GUI smoke 使用临时项目目录，自动测试采集、保存、回放、定位、PCD 加载并退出。测试项目会删除，截图按指定路径保留。日常演示请用 `scripts/run_demo.sh`，项目长期保存在单独演示目录。

不安装 ROS 时也可以开发 UI：

~~~bash
cmake -S src/scanner_ui -B build-ui -DSCANNER_STANDALONE=ON
cmake --build build-ui --parallel 2
export PYTHONPATH="$PWD/src/scanner_backend${PYTHONPATH:+:$PYTHONPATH}"
./build-ui/scanner_ui --demo --project-root "$HOME/LidarScannerDemoProjects"
~~~

仍需系统 Qt / VTK / numpy。纯离线查看不需要 rclpy；实时模式后台无法加载 ROS 时会提示原因，项目 / PCD 仍可查看。

## 运维与恢复

默认 socket 位于 XDG_RUNTIME_DIR，否则在 `/tmp/lidar-scanner-用户ID/`；权限 0600。软件启动会复用现有后台，项目目录另有独占锁，禁止两个服务操作同一目录。自定义 --socket 仅用于开发，不解决同目录多实例限制。

驱动日志在 `~/.local/share/lidar_scanner/logs/radar.log`，项目 mapper / recorder 日志在项目 logs。原始 bag 无 metadata.yaml 表示未正常关闭；保留原件，在副本上用 ROS 2 bag 工具恢复 / reindex 并验证可读性。软件不声称自动修复所有 MCAP / SQLite 数据库损坏。

软件的自动恢复以已落盘的完整 XYZI 点记录为边界；崩溃最后的未刷盘队列、系统缓存及损坏存储无法承诺恢复。没有静默丢弃归档队列的策略，队列满会明确中断本次项目。


## v0.2 手机控制扩展

新增USB AOA手机模式，原Qt功能保留，两个实时模式互斥。手机掉线继续采集；雷达掉线终结项目的规则不变。需求、架构、部署和增量验收统一见 [手机控制扩展](07_mobile_aoa.md) 与 [USB协议](USB_PROTOCOL.md)。
