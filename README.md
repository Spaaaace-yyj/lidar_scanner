# Lidar Scanner

已有扫描仪录包可用新增的 [DUFOMap离线测试流程](docs/09_dufomap.md) 导出逐帧数据、生成静态地图，并与被删除点对照；支持直接指定完整项目目录。

Ubuntu 22.04 / ROS 2 Humble 上的手持激光建图工作台。使用 DJI 农业机拆机 MID360-Agras、Point-LIO、中文 Qt Widgets + VTK 界面，完成设备控制、在线建图、项目保存和离线查看。

第一版的操作流程是：**新建项目 → 连接雷达 → 开始建图 → 停止并保存 → 查看地图或回放项目**。部署完成后，使用者从应用菜单打开软件即可，不需要操作 ROS 2 终端。

![Qt / VTK 合成演示实际运行截图](docs/images/ui-demo.png)

> 当前包含 v0.2 手机扩展，原Qt功能保留。自动测试、完整工作空间构建和 GUI 演示流程的结果见 [交付记录](docs/06_delivery_report.md)。真实 Agras 雷达的时间同步、IMU 单位、外参、长时间扫描和建图精度仍需按 [验收清单](docs/03_test_acceptance.md) 在设备上确认。

## USB 手机终端（v0.2）

长时间扫描后手机点云/路径延迟的修复、性能指标和复测方法见 [预览性能说明](docs/08_preview_performance.md)。本次升级需要同时更新电脑后台和手机APK。

新增小米14 / HyperOS3.0.307.0 横屏手机控制端：[lidar_scanner_mobile](https://github.com/Spaaaace-yyj/lidar_scanner_mobile)。USB直接AOA，支持建图、雷达控制、项目管理、点云/PCD查看和回放。手机拔线后电脑继续扫描，重连恢复状态。

```bash
./scripts/install_dependencies.sh
./build.sh
./scripts/install_aoa_rules.sh
# 首次加组后注销重新登录，再接手机
./scripts/start_mobile_service.sh
```

**Qt与手机模式互斥**：Qt继续使用 `./scripts/start_scanner.sh`；手机模式使用独立入口 `./scripts/start_mobile_service.sh`。切换前关闭当前服务并等待保存完成。详细部署、断线语义与验收见 [手机AOA说明](docs/07_mobile_aoa.md)，APK编译见手机仓库README。当前自动测试不替代真实手机/雷达硬件验收。

v0.2 的完整 Ubuntu / Humble、Qt、Point-LIO / MCAP 自动验证已通过，结果见 [交付记录](docs/06_delivery_report.md)。手机端 [APK 与验证记录](https://github.com/Spaaaace-yyj/lidar_scanner_mobile/actions/runs/48721544734) 已提供；小米 14 实际 USB 连接与扫描性能按真机清单验收。

## 第一版功能

- 雷达驱动启动、停止和手动重启；显示点云 / IMU 连接状态与频率。
- Point-LIO 在线建图，同时保存原始 ROS 2 bag、输出点云、里程计、轨迹、配置和日志。
- 每个项目保存完整输出地图 `map.pcd`，以及 Point-LIO 自身生成的 PCD 分片。
- VTK 三维点云、高度 / 强度着色、轨迹、位姿坐标轴；相机跟随，鼠标旋转、平移、缩放、俯视和适应地图。
- 项目新建、重命名、导出、打开目录和移入可恢复的回收站。
- 无需运行 ROS 的项目输出回放：播放、暂停、0.25–4 倍速、时间轴定位；打开 ASCII / binary / binary_compressed PCD。
- Qt 离线导航地图导出：完整项目或外部 PCD → LCRM **dev_new_urdf** 分支使用的 GICP `scan.pcd`、同一 map 坐标的 Nav2 PGM / YAML、三维查看副本、转换记录和启动脚本；附带 lc_sentry2027 的 TF 参考。[操作与坐标说明](docs/10_navigation_export.md)。旧版针对 main 的导航包请重新导出。
- 二维地面采用局部分位数、PCA 法向和从地面起点扩展，支持连续坡道，最大坡度默认 30°；Qt 可调整坡度、地形尺寸和仅二维生效的天花板 Z 上限，GICP 点云保留完整。
- 离线点云整理与地面校正：默认 2 cm 体素平均、统计离群过滤、可选的温和表面收薄；拾取一块平整地面后拟合平面，对整张地图旋转、平移到 Z=0。另存结果、对照查看，继续导出导航地图。[操作说明](docs/11_cloud_processing.md)。
- 雷达断联、建图 / 录包退出、写盘失败、低磁盘空间会结束当前项目并尝试保存已有数据。恢复设备后必须新建项目，不能续接旧项目。
- 明确标记的合成数据演示模式，可在没有雷达时体验完整界面流程。

不包含回环、位姿图优化、离线重新运行 Point-LIO、相机彩色点云或拼接多个扫描项目。地图是局部坐标系的 LIO 输出，尚未做测量精度认证。

## 安装与启动

先在 Ubuntu 22.04 安装 [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)，再执行一次：

~~~bash
git clone https://github.com/Spaaaace-yyj/lidar_scanner.git
cd lidar_scanner
./scripts/install_dependencies.sh
./build.sh
./scripts/install_desktop.sh
./scripts/start_scanner.sh
~~~

以后在应用菜单启动 **手持激光扫描仪**。首次在“设备与存储设置”填写雷达与电脑网口 IP，先完成系统网卡的静态 IP 配置。默认项目目录为 `~/LidarScannerProjects`。本仓库已包含官方 `livox_ros_driver2` 消息及 SDK 文件；Agras 驱动发布官方 `livox_ros_driver2/msg/CustomMsg`，不使用同字段的私有消息代替它。

构建与启动统一使用系统 Python 3.10，可从激活 Conda 的终端调用脚本；若已有 Python 3.8 产物或报消息类型支持不可用，关闭软件后执行 `./build.sh --fresh`，旧产物会备份。详见 [Python 环境不匹配修复](docs/05_deployment.md)。

无设备演示：

~~~bash
./scripts/run_demo.sh
~~~

演示项目放在 `~/LidarScannerDemoProjects`，界面和清单标明 DEMO；不会生成伪装成真实数据的 rosbag。

## 项目数据

| 文件或目录 | 内容 |
| --- | --- |
| `project.json` | 项目名称、模式、状态、统计、错误和产物索引 |
| `raw/` | MCAP（默认）或 SQLite3 rosbag2，包含原始雷达、IMU、建图输出、里程计、TF、Path |
| `map.pcd` | 所有已接收建图输出点的 binary XYZI 地图，不受 UI 预览抽稀影响 |
| `pointlio/*.pcd` | Point-LIO 原生 PCD 分片及最后一个尾片 |
| `trajectory.tum` / `odometry.csv` | 完整已接收位姿，保留 ROS 时间戳；CSV 不包含速度 / 协方差，完整 Odometry 在 bag 中 |
| `capture/` | 输出点云归档与时间索引，用于不依赖 ROS 的界面回放 |
| `config/` / `logs/` | 设备配置、实际算法配置快照与子进程日志 |

地图包含重复观测；`map.pcd` 和 Point-LIO 原生 PCD 可能因算法内部抽样、ROS 传输和保存时序而点数不同。UI 默认只显示最多 12 万点的有界预览，全量地图保存在磁盘。大型项目保存时还需要额外空间生成 `map.pcd`，详见部署文档。

## 工程交付文档

| 文档 | 用途 |
| --- | --- |
| [需求规格说明](docs/01_requirements.md) | 甲方已确认决策、需求编号、范围和验收标准 |
| [架构与详细设计](docs/02_architecture.md) | 组件、状态机、接口、存储格式和故障处理 |
| [测试与验收](docs/03_test_acceptance.md) | 需求追踪、自动验证和现场验收步骤 |
| [使用说明](docs/04_user_manual.md) | 仅通过界面扫描、查看、回放与故障恢复 |
| [部署与开发](docs/05_deployment.md) | 依赖、构建、配置、调试和测试命令 |
| [交付记录](docs/06_delivery_report.md) | 实测结果、已知限制和待现场确认事项 |
| [机器人导航地图导出](docs/10_navigation_export.md) | dev_new_urdf 适配、Qt / CLI 操作、三维/二维同帧、部署和验证 |
| [点云整理与地面校正](docs/11_cloud_processing.md) | 2 cm 体素、去噪/收薄、拾取地面校平、原图对比与导航衔接 |
| [第三方来源与协议](THIRD_PARTY_NOTICES.md) | Agras 社区驱动、Point-LIO、Livox 等出处 |

## 测试

~~~bash
./scripts/test_backend.sh
# 完成构建后，演示模式下自动执行 UI 流程并截图：
source install/setup.bash
ros2 run scanner_ui scanner_ui --demo --smoke-test /tmp/lidar-scanner-ui.png
~~~

[GitHub Actions](https://github.com/Spaaaace-yyj/lidar_scanner/actions) 在 Ubuntu 22.04 / ROS 2 Humble 容器中构建完整工作空间，并在 Xvfb + 软件 OpenGL 下执行 Qt/VTK 演示验收。

## 来源与协议

Agras 驱动来自 [xiaobai0818/mid360-agras-ros](https://gitee.com/xiaobai0818/mid360-agras-ros)，本项目使用 [Spaaaace-yyj 的 ROS 2 适配版本](https://github.com/Spaaaace-yyj/Mid360-Agras-ros2-driver)。随仓库的驱动 `package.xml` 声明 MIT；当前副本未附上游独立 LICENSE 文本，因此这里保留这一声明并注明出处，不补造原作者授权文件。

Point-LIO 算法来自 [hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO)，沿用仓库已有 ROS 2 移植版本。官方消息来自 [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)。各第三方目录保持原协议；新增应用代码的 BSD-3-Clause 许可范围见 [LICENSE](LICENSE)，不能将整个工作空间简单视为同一许可。
