# 架构与详细设计

## 组件与边界

Qt 主进程负责界面和 VTK 渲染；本机 Python 后台负责 ROS 接口、进程生命周期、存储和回放。Python 后台不参与 Point-LIO 算法计算。把写盘与设备控制移出 GUI，使 Qt 事件循环保持可响应，也允许没有 ROS 时查看历史项目。

~~~mermaid
flowchart TD
  UI["Qt Widgets / VTK"] <--> IPC["本机 Unix socket"]
  IPC <--> M["项目与采集状态机"]
  M --> P["受管进程组"]
  M <--> S["项目归档与回放"]
  P --> D["Agras 驱动"]
  P --> L["Point-LIO"]
  P --> B["rosbag2 recorder"]
  D --> L
  D --> B
  L --> B
  L --> R["ROS 观测接口"]
  R --> M
~~~

| 模块 | 职责 |
| --- | --- |
| `scanner_ui` | C++17、Qt5 Widgets / Network / OpenGL、VTK9；不链接 ROS GUI 插件 |
| `manager.py` | 单一长任务、项目状态、前置条件、故障收尾与关闭 |
| `ros_bridge.py` | 官方消息订阅、PointCloud2 标准布局转换、位姿校验、保存服务 |
| `processes.py` / `child.py` | argv 启动、独立进程组、日志、优雅退出及父进程死亡处理 |
| `storage.py` | 原子清单、单写盘线程、完整输出归档、PCD 流式导出与恢复 |
| `replay.py` / `pcd.py` | 按时间索引重放、可取消定位、三种 PCD 读取、有界体素预览 |
| `ipc.py` | JSON 行协议、单实例锁、0600 socket、最多 4 个客户端、有界发送队列 |
| `navigation_export.py` | 无 ROS 的完整 PCD 读取、dev_new_urdf 三维/二维同帧导出、URDF 关节链参考、局部地形栅格及配套地图包 |
| `terrain.py` | 有界低层 XY 采样、局部分位数、PCA 法向、30° 默认坡度约束、真实台阶检测与地面起点连通扩展；只服务二维投影 |
| `cloud_processing.py` | 完整 PCD 加权体素归并、分批 KD 树滤波/有界局部平面收薄、拾取地面 RANSAC/稳健细化、整图 SE(3) 校平及溯源记录 |

导航导出由 `navigation.export` 提交单一后台任务，参数含 `pcd`、新目录 `output`、可选项目 `id`、`options`、`robot_urdf` 和 `joint_positions`。`status.navigation_progress` 显示进度，成功发送 `navigation.exported` 并更新项目产物索引；同一核心由 CLI 独立调用，不要求 ROS 运行。坐标、资源与失败边界见[导航导出详细设计](10_navigation_export.md)。

点云整理由 `pcd.process` 提交，参数含 `pcd`、新目录 `output`、`options` 和可选项目 `id`；`pcd.process.cancel` 请求取消。`status.processing_progress` 显示进度，完成发送 `pcd.processed`、将新点云自动打开并更新项目 `processing_results`，取消发送 `pcd.processing_cancelled`，不作为采集故障。原始轨迹/录包保留原坐标，打开结果时重置旧视图姿态，避免混帧；处理与采集/导航导出互斥。

算法和驱动作为已有组件集成。Point-LIO 的本期变更限于 C++17 文件系统支持、可配置 PCD / 日志目录、原子 PCD 写入、保存服务和退出处理，没有添加优化算法。

## 状态机与收尾

~~~mermaid
stateDiagram-v2
  [*] --> ready: 新建项目
  ready --> starting: 检查传感器与磁盘
  starting --> initializing: 录包就绪并启动算法
  initializing --> scanning: 首个点云与位姿
  initializing --> finalizing: 停止或故障
  scanning --> finalizing: 停止或故障
  starting --> finalizing: 启动失败
  finalizing --> completed: 正常保存
  finalizing --> interrupted: 故障或保存不完整
  completed --> [*]
  interrupted --> [*]
~~~

应用的 viewing / replaying 是浏览状态，不改变已结束项目的采集状态。重启驱动时若仍有活动项目，先以 interrupted 状态保存，然后停止 / 启动驱动；不会重置旧项目为 draft。

启动顺序：检查新项目与新鲜原始 LiDAR / IMU → 建立归档 → 复制配置 → 启动 recorder → 检查存储文件已创建且进程存活 → 启动 Point-LIO → 等待首个输出云及位姿。超时和初始化阶段停止均能收尾。

结束顺序：请求 Point-LIO 保存服务 → 向本软件的算法进程组发送 SIGINT 并等待退出保存 → 停止 recorder，让其生成元数据 → 排空输出归档队列 → 流式生成 map.pcd → 保存清单与统计 → 更新 UI。SIGINT 超时后依次 TERM / KILL，强制退出会标记项目异常，不承诺 bag 已完整关闭。仅管理本软件创建的进程组，不使用全局 pkill。

断联默认 3 秒无原始雷达或 IMU 数据触发；算法输出默认 6 秒停更也触发。检查维度包含 mapper / recorder 退出、磁盘低于 1 GiB、写盘错误和队列溢出。初始化超时默认 45 秒。结束项目后始终要求新项目扫描。

## ROS 接口

| 话题 / 服务 | 类型 | 用途 |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | Agras 原始逐点时间数据；SensorDataQoS 观测 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 原始惯性数据；SensorDataQoS 观测 |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | `camera_init` 世界坐标输出；可靠订阅深度 20 |
| `/aft_mapped_to_init` | `nav_msgs/msg/Odometry` | 位姿归档；可靠订阅深度 400 |
| `/tf`, `/tf_static`, `/path` | 标准 ROS 消息 | 一并录入 bag |
| `/point_lio/save_map` | `std_srvs/srv/Trigger` | 请求保存 Point-LIO 当前 PCD 尾片 |

默认话题可以在退出应用后修改配置并重启；运行时设置界面只开放 IP、目录、算法配置和预览设置。云和位姿必须与 `map_frame` 相同，否则停止扫描，避免把不同坐标的数据混入地图。启动前拒绝已有外部建图输出发布者；实际部署建议为扫描仪使用独立 ROS_DOMAIN_ID。

Point-LIO 参数沿用现有 ROS 2 移植版的斜杠键，如 `pcd_save/directory`，不能擅自替换成点分层参数。每个项目保留实际基础配置和覆盖配置。官方 Livox 包仅提供消息及依赖，Agras 运行时不启动官方雷达节点。

## 存储协议（schema_version = 1）

项目 ID 使用时间与随机后缀，用户名称独立。目录内不拼接用户项目名称。项目根目录有进程锁，同一数据目录不允许两个后台同时恢复 / 修改；不同 socket 也受限制。

`capture/clouds.bin` 是按帧追加的 little-endian float32 XYZI，每点 16 字节；`frames.jsonl` 每行含 `t_ns`（开始后单调时间）、`stamp_ns`（原 ROS 时间）、`offset`（字节）、`count`。每一帧先入完整归档，再进入显示用体素缓存；预览抽稀不改变归档。未接收到的 DDS 数据不可能通过此归档补齐，因此另存原始 bag 便于复核。

`odometry.csv` 逐条保存 stamp_ns、xyz、四元数 xyzw；`trajectory.tum` 保存九位小数时间和相同位姿。完整速度 / 协方差信息在 bag 的 Odometry 内。`poses.jsonl` 以约 50 ms 间隔建立显示索引。回放时钟使用单调采集时间，不依赖机器当前时间，也不因 ROS 时间跳变导致时间轴倒退。

map.pcd 从全部归档流式输出，内存不会随总地图点数线性增长；地图包含重复观测，不等于全局优化地图。Point-LIO 默认每 100 帧写原生分片，最后保存未满分片，避免 interval=-1 无界累积。本地目录保留既有上游示例 PCD，但软件不将它当作用户项目。

## 本机 IPC

请求示例：`{"id":1,"method":"project.create","params":{"name":"楼层扫描"}}`，以换行结束。响应为 `{"id":1,"ok":true,"result":...}`；错误为 ok=false 与 error.message。事件为 `{"event":"status","data":...}`。不通过 shell 执行来自 UI 的字符串。

方法包括 status、settings.get/update、projects.list、project.create/open/info/rename/trash/export、driver.start/stop/restart、scan.start/stop、pcd.open、replay.open/play/pause/seek/speed/close、shutdown。事件包括 status、projects、project、cloud、pose、view.reset、replay、pcd.loaded、log、error、exported。

cloud.xyzi 为 base64 编码的标准 XYZI 预览；每次发送完整有界预览，最高约 4 Hz；pose 为 xyzw 位姿，最高 20 Hz；状态约 2 Hz。慢客户端的发送队列满时断开重连，采集继续；UI 重连可查询现有状态。所有长任务异步执行，第二个变更任务明确返回忙碌；退出请求能中止初始化并排队收尾。

## 回放和显示限制

回放直接读取历史建图输出，拖动时间轴时从项目起点重建所选时刻的累计预览，可取消旧定位任务。复杂度与所选时间前的帧数有关，大项目定位可能较慢；当前不提供分层磁盘 LOD 或关键帧预览检查点。定位后轨迹从当前显示位置继续绘制，完整轨迹始终在项目文件里。

PCD binary 用 mmap 抽样，ASCII 流式抽样；binary_compressed 需解压，默认最多 512 MiB 的声明长度，超出时提示转换为 binary 后查看。预览缓存优先覆盖有界区域，不保证把超大场景全部细节同时显示。完整归档和 PCD 不受该上限影响。


## v0.2 手机控制扩展

新增USB AOA手机模式，原Qt功能保留，两个实时模式互斥。手机掉线继续采集；雷达掉线终结项目的规则不变。需求、架构、部署和增量验收统一见 [手机控制扩展](07_mobile_aoa.md) 与 [USB协议](USB_PROTOCOL.md)。
