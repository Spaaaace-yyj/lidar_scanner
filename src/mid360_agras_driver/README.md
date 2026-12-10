# Mid360 Agras ROS 2 Driver

来源：本驱动基于 [xiaobai0818/mid360-agras-ros](https://gitee.com/xiaobai0818/mid360-agras-ros) 的社区协议实现，使用 [Spaaaace-yyj 的 ROS 2 适配版本](https://github.com/Spaaaace-yyj/Mid360-Agras-ros2-driver)。当前 `package.xml` 声明 MIT，随本仓库副本未附独立 LICENSE 文本；保留原作者 xiaobai 的维护信息，不补造上游许可文件。整个扫描仪工作空间的协议边界见根目录 `THIRD_PARTY_NOTICES.md`。

用于 DJI 农业无人机拆机版 MID360（Mid360-Agras）的 ROS 2 驱动，使用社区实现的 Agras 协议，通过 UDP 收发控制指令、点云和 IMU 数据。自定义点云使用官方 `livox_ros_driver2/msg/CustomMsg`，可接入订阅该类型的 Point-LIO 等程序。

本驱动实现 Agras 版本的控制协议。不同固件的设备行为需要实机确认，普通零售版 MID-360 请使用与其协议匹配的驱动。

## 功能

- 发布 `sensor_msgs/msg/PointCloud2` 点云，提供 RViz 配置。
- 可切换为官方 `livox_ros_driver2/msg/CustomMsg`，包含逐点时间偏移。
- 发布 `sensor_msgs/msg/Imu`，提供 UDP 收包及丢包统计。
- 支持自动启动采样、退出待机、水平视场设置、距离过滤，以及按需修改雷达的数据目的地址。

## 环境与依赖

推荐环境：Ubuntu 22.04、ROS 2 Humble、支持 C++17 的编译器。以下命令以已经安装 ROS 2 Humble 为前提。

本包**强制依赖官方 [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) 的 ROS 2 消息及类型支持**，包括 `CustomMsg` 和其内嵌的 `CustomPoint`。即使选择 PointCloud2 输出，编译时也必须提供该依赖。缺少包时，`find_package(livox_ros_driver2 REQUIRED)` 会报错，不会回退到私有消息。

其余主要依赖为 `ament_cmake`、`rclcpp`、`sensor_msgs`、`std_msgs`、`launch_ros` 和 `rviz2`，可通过 `rosdep` 安装。官方驱动包自身的构建还需要 Livox-SDK2。

| 路径 | 内容 |
| --- | --- |
| `common/include/mid360_agras/` | 协议、设备会话及点云打包接口 |
| `common/src/` | UDP 通信、Agras 控制协议与数据解析 |
| `common/test/protocol_test.cpp` | 无需雷达的协议自测 |
| `src/driver_node.cpp` | ROS 2 节点与话题发布 |
| `config/MID360_agras.yaml` | 默认参数 |
| `launch/` | PointCloud2、CustomMsg 启动入口 |
| `rviz/mid360.rviz` | 默认 RViz 配置 |

协议源码已包含在仓库的 `common/` 目录中，无需在工作空间外另放源码。本包不再生成自己的 `CustomMsg` / `CustomPoint`，消息定义统一来自官方依赖包。

## 编译安装

### 1. 准备构建工具

```bash
sudo apt update
sudo apt install -y build-essential cmake git python3-colcon-common-extensions python3-rosdep

source /opt/ros/humble/setup.bash
rosdep update
```

如果这台电脑从未初始化过 `rosdep`，先执行一次 `sudo rosdep init`，再执行 `rosdep update`。

### 2. 准备官方 livox_ros_driver2

如果你已经为 Point-LIO 编译过官方驱动包，直接 `source` 那个工作空间的 `install/setup.bash`，并执行下方的接口检查即可，无需重复安装。后续示例使用 `~/Code/mid360/livox_ws`，已有工作空间时替换为实际路径。

尚未安装时，先构建 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2#2-installation)：

```bash
mkdir -p ~/Code/mid360
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/Code/mid360/Livox-SDK2
cmake -S ~/Code/mid360/Livox-SDK2 -B ~/Code/mid360/Livox-SDK2/build
cmake --build ~/Code/mid360/Livox-SDK2/build -j2
sudo cmake --install ~/Code/mid360/Livox-SDK2/build
sudo ldconfig
```

再按官方 Humble 构建方式安装消息包。官方 `build.sh` 会清理它所在工作空间的 `build/`、`install/`、`devel/`，以下将它放在独立的 `livox_ws` 中：

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/Code/mid360/livox_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git \
  ~/Code/mid360/livox_ws/src/livox_ros_driver2

cd ~/Code/mid360/livox_ws/src/livox_ros_driver2
cp package_ROS2.xml package.xml
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble
./build.sh humble
```

构建完成或加载已有官方工作空间后，检查官方包及消息接口：

```bash
source ~/Code/mid360/livox_ws/install/setup.bash
ros2 pkg prefix livox_ros_driver2
ros2 interface show livox_ros_driver2/msg/CustomMsg
ros2 interface show livox_ros_driver2/msg/CustomPoint
```

只需编译、加载官方包，不需要运行官方雷达节点；实际设备通信由本社区驱动完成。

### 3. 编译社区驱动

```bash
source /opt/ros/humble/setup.bash
source ~/Code/mid360/livox_ws/install/setup.bash
mkdir -p ~/Code/mid360/mid360-agras_ws/src
cd ~/Code/mid360/mid360-agras_ws/src
git clone https://github.com/Spaaaace-yyj/Mid360-Agras-ros2-driver.git mid360_agras_driver

cd ~/Code/mid360/mid360-agras_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble \
  --skip-keys livox_ros_driver2
colcon build --packages-select mid360_agras_driver
source install/setup.bash
```

`--skip-keys livox_ros_driver2` 仅让 rosdep 跳过上一节已从源码安装的官方包，不会解除 CMake 对该包的强制依赖。

### 4. 更新现有安装

从旧的私有消息版本更新时，先加载官方包，再清理本包的 CMake 缓存并重新编译：

```bash
source /opt/ros/humble/setup.bash
source ~/Code/mid360/livox_ws/install/setup.bash
cd ~/Code/mid360/mid360-agras_ws
git -C src/mid360_agras_driver pull --ff-only
colcon build --packages-select mid360_agras_driver --cmake-clean-cache
source install/setup.bash
```

本包的 ROS 名称是 `mid360_agras_driver`，与 GitHub 仓库名不同。不要在同一个工作空间保留两个同名 ROS 包。

## 网络配置

先按设备实际要求接好供电和网线。默认参数如下；拆机设备的实际 IP 和数据目的地址应以设备当前配置、启动日志或抓包结果为准。

| 项目 | 默认值 | 用途 |
| --- | --- | --- |
| 雷达 IP | `192.168.1.10` | 控制目标及接收数据的源 IP 过滤 |
| 电脑网口 IP | `192.168.1.20` | 本机监听地址，需在网卡上实际配置 |
| 控制端口 | UDP `60000` | 雷达端的控制服务；电脑使用临时源端口 |
| 点云接收端口 | UDP `60001` | 电脑监听 |
| IMU 接收端口 | UDP `60003` | 电脑监听 |
| 设备发现端口 | UDP `50000` | 电脑监听发现消息 |

使用系统网络设置为连接雷达的网卡配置同网段地址。例如，网卡名为 `enp3s0` 时，可临时配置：

```bash
# 将 enp3s0 换成实际连接雷达的网卡名
ip -br addr
sudo ip link set dev enp3s0 up
sudo ip addr add 192.168.1.20/24 dev enp3s0
ip route get 192.168.1.10
```

以上 `ip` 命令不持久保存配置；如果网卡已有该地址，无需重复添加。设置 YAML 或启动参数中的 `host_ip` 不会替你配置电脑网卡。

`configure_dest` 默认为 `false`，驱动沿用雷达当前的点云和 IMU 目的地址。如果设备仍向原飞控或另一台电脑发送数据，可在确认本机 IP 后使用 `configure_dest:=true`，让驱动尝试写入并回读点云、IMU 目的 IP 和端口。该选项会修改设备端的数据目的配置，不会修改雷达自身的 IP。

设备发现只打印发现到的 IP 和序列号，不会自动替换 `lidar_ip`。接收线程只接收源 IP 与 `lidar_ip` 匹配的数据包。

## 启动

每个新终端先加载环境：

```bash
source /opt/ros/humble/setup.bash
source ~/Code/mid360/livox_ws/install/setup.bash
source ~/Code/mid360/mid360-agras_ws/install/setup.bash
```

### PointCloud2 与 RViz

```bash
ros2 launch mid360_agras_driver rviz_MID360_launch.py
```

仅运行驱动，不启动 RViz：

```bash
ros2 launch mid360_agras_driver rviz_MID360_launch.py rviz:=false
```

按实际网络覆盖 IP；需要修改设备的数据目的地址时，再加上 `configure_dest:=true`：

```bash
ros2 launch mid360_agras_driver rviz_MID360_launch.py \
  lidar_ip:=192.168.1.10 host_ip:=192.168.1.20 configure_dest:=true
```

RViz 默认使用 `/livox/lidar` 和固定坐标系 `livox_frame`。更改 `lidar_topic` 或 `frame_id` 后，需要同步修改 RViz 的 Topic 和 Fixed Frame。驱动本身不发布 TF。

### 官方 CustomMsg 与 Point-LIO

```bash
ros2 launch mid360_agras_driver msg_MID360_launch.py
```

此入口默认使用 `xfer_format=1`，不启动 RViz。自定义消息不能直接交给 RViz 的 PointCloud2 显示器。

此时 `/livox/lidar` 的实际发布类型为官方 `livox_ros_driver2/msg/CustomMsg`，内嵌点类型也是官方 `livox_ros_driver2/msg/CustomPoint`。Point-LIO 如果订阅该官方消息，无需修改消息命名空间或增加类型转换节点；在对应版本的配置中选择 Livox CustomMsg 输入分支，并将雷达、IMU 话题设为 `/livox/lidar`、`/livox/imu`。

启动后检查发布端与 Point-LIO 订阅端是否使用相同消息类型：

```bash
ros2 topic type /livox/lidar
ros2 topic info /livox/lidar -v
```

CustomMsg 模式应显示 `livox_ros_driver2/msg/CustomMsg`。仍需按具体 Point-LIO 版本检查逐点时间、IMU 单位和雷达到 IMU 外参，消息类型一致不代表这些配置已经完成。

## 配置与参数优先级

默认配置文件为 `config/MID360_agras.yaml`，必须保留 ROS 2 参数层级：

```yaml
mid360_agras_driver:
  ros__parameters:
    lidar_ip: "192.168.1.10"
    host_ip: "192.168.1.20"
    publish_freq: 10.0
```

上述代码只演示结构，完整参数见仓库中的 YAML。

launch 默认保留 YAML 配置，只有非空启动参数才覆盖对应项。输出格式有入口默认值：`rviz_MID360_launch.py` 为 `0`，`msg_MID360_launch.py` 为 `1`，可通过 `xfer_format:=0` 或 `xfer_format:=1` 显式更改。

所有下表中的节点参数均可通过同名 `参数:=值` 覆盖。布尔启动参数使用 `true` / `false`。

额外的启动参数为 `rviz` 和 `params_file`，后者允许使用独立配置文件：

```bash
ros2 launch mid360_agras_driver rviz_MID360_launch.py \
  params_file:=/absolute/path/MID360_agras.yaml \
  publish_freq:=20.0 max_range:=50.0 rviz:=false
```

修改源码目录中的 YAML 后，执行 `colcon build --packages-select mid360_agras_driver`，然后重新启动。launch 默认读取安装目录中的配置；使用外部 `params_file` 时直接读取指定文件。

| 参数 | YAML 默认值 | 说明 |
| --- | --- | --- |
| `lidar_ip` | `192.168.1.10` | 雷达 IPv4 地址 |
| `host_ip` | `192.168.1.20` | 本机监听 IP；`0.0.0.0` 监听所有本机地址 |
| `cmd_port` | `60000` | 雷达控制端口 |
| `point_port` | `60001` | 本机点云接收端口 |
| `imu_port` | `60003` | 本机 IMU 接收端口 |
| `discover_port` | `50000` | 本机设备发现端口 |
| `discover_sec` | `1.0` | 启动时监听发现消息的秒数，`<=0` 跳过，最大 `10` |
| `fov_start` | `0` | 水平视场起始角，整数度 |
| `fov_stop` | `360` | 水平视场终止角，整数度 |
| `xfer_format` | `0` | `0`：PointCloud2；`1`：CustomMsg；launch 入口有各自默认值 |
| `publish_freq` | `10.0` | 点云聚合发布频率，限制为 `0.5–100 Hz` |
| `frame_id` | `livox_frame` | 点云和 IMU 的 `header.frame_id` |
| `lidar_topic` | `livox/lidar` | 点云话题；无命名空间时为 `/livox/lidar` |
| `imu_topic` | `livox/imu` | IMU 话题；无命名空间时为 `/livox/imu` |
| `auto_sampling` | `true` | 尝试将设备切换到采样状态 |
| `standby_on_exit` | `true` | 本进程成功开启过采样时，正常退出尝试关闭采样并进入待机 |
| `configure_dest` | `false` | 尝试修改设备的点云及 IMU 目的 IP、端口 |
| `publish_fill` | `false` | 是否保留零坐标填充点 |
| `max_range` | `80.0` | 最大发布距离，单位米；`<=0` 不做距离裁剪 |
| `line_num` | `4` | 用于生成点的 `line` 字段，限制为 `1–64` |

`fov_start=0, fov_stop=360` 表示全周，会尝试关闭设备 ROI；例如 `350 → 10` 表示跨过 0° 的窗口。驱动会尝试写入设备视场参数，并在发布端做水平角过滤。

`publish_freq` 调整点云的聚合周期，不设置雷达扫描频率，也不设置 IMU 采样频率。IMU 队列每 5 ms 检查并发布一次，话题实际频率由设备数据决定。当前节点在启动时读取参数，更改参数后应重启节点。

## 话题与数据约定

| 话题 | 消息类型 | 发布条件 |
| --- | --- | --- |
| `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | `xfer_format=0` 且有有效点 |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `xfer_format=1` 且有有效点 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 收到 IMU 数据包 |

两个点云格式共用同一默认话题，每次启动只选择一种。点云和 IMU 发布器默认均为 Reliable、Volatile，队列深度分别为 16、400。

- 点云坐标单位为米，沿用设备坐标轴，没有额外外参变换。
- PointCloud2 包含 `x`、`y`、`z`、`intensity`、`tag`、`line`、`timestamp`，每点 26 字节。`timestamp` 为 `FLOAT64`，存放的是纳秒数；适配下游程序时应确认其期望的时间单位。
- CustomMsg 的 `timebase` 为首点时间，单位纳秒；`offset_time` 为相对首点的纳秒偏移。
- 当包的时间类型及数值符合当前实现的 Unix 纳秒时间判断时，采用设备时间；否则使用电脑接收时的系统时间，再根据包内间隔生成逐点时间。当前实现不负责设备授时或时钟同步。
- `line` 按包内点序号对 `line_num` 取模生成，不代表经过确认的物理激光通道编号。
- IMU 的角速度和加速度直接使用设备包中的浮点值，没有单位换算、偏置校正或坐标变换；接入 SLAM 前应核对对应固件的单位及静止重力读数。姿态未提供，`orientation_covariance[0] = -1`。

## 检查输出

在已加载工作空间环境的另一终端执行；`hz` 命令会持续运行，按 `Ctrl+C` 后再执行下一条：

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /livox/lidar -v
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /livox/imu --once
ros2 param get /mid360_agras_driver lidar_ip
ros2 param get /mid360_agras_driver host_ip
```

默认每 5 秒输出一次点云包速率、有效点速率、过滤情况、点云丢包数及 IMU 包速率。节点或话题存在不代表雷达已正确发包，应结合频率、收包统计和抓包判断。

## 常见问题

### `Could not find ... livox_ros_driver2Config.cmake`

先确认官方 `livox_ros_driver2` 已按 ROS 2 / Humble 构建，并在编译本包的终端加载其 `install/setup.bash`。`ros2 pkg prefix livox_ros_driver2` 和两个 `ros2 interface show` 命令应均成功。仅克隆官方源码而没有编译、加载环境，无法提供本包需要的消息头文件和类型支持库。

### Point-LIO 仍订阅不到 CustomMsg

确认只运行一个社区雷达节点，并使用 `msg_MID360_launch.py` 或显式指定 `xfer_format:=1`。用 `ros2 topic info /livox/lidar -v` 核对双方类型均为 `livox_ros_driver2/msg/CustomMsg`，同时检查 QoS 和话题名称。旧的 `mid360_agras_driver/msg/CustomMsg` 订阅端需要改用官方类型。

### `Cannot have a value before ros__parameters`

传给 `--params-file` 的文件缺少 ROS 2 参数层级。检查 `mid360_agras_driver:` → `ros__parameters:` → 参数的缩进；修复源码配置后重新编译。可用下面的命令确认当前加载的是哪个安装位置：

```bash
ros2 pkg prefix --share mid360_agras_driver
```

### 修改 YAML 后参数没有变化

先确认已经重新编译并加载正确的 `install/setup.bash`，以及启动命令没有显式覆盖该参数。输出格式还受 launch 入口默认值影响。通过 `ros2 param get` 查看节点实际值。

### `找不到公共协议源码`

确认克隆了完整仓库，包含 `common/include/` 和 `common/src/`，并更新了 `CMakeLists.txt`。当前版本使用包内的 `common/`，不再依赖原压缩包的外部目录布局。

### `控制口无应答`、`还没有点云` 或只有话题没有数据

检查电脑网口地址、雷达 IP、路由、设备目的 IP/端口、端口占用和防火墙。驱动会在控制口无应答时继续被动接收；这只在雷达已经向本机发包时有效。

```bash
ip -br addr
ip route get 192.168.1.10
ss -lunp

# 需要安装 tcpdump；网卡名按实际替换
sudo tcpdump -ni enp3s0 'udp and (port 50000 or port 60000 or port 60001 or port 60003)'
```

如启用了防火墙，应按实际配置允许雷达与本机之间所需的 UDP 流量。不要同时运行多个驱动实例接收同一设备。日志出现“本机没有指定 IP，改为监听 0.0.0.0”时，仍需修正网卡地址或 `host_ip`；监听所有地址不会改变雷达的目的地址。

### RViz 没有显示点云

确认输出为 PointCloud2，检查话题是否有数据、RViz 的 Topic 和 Fixed Frame 是否匹配。默认固定坐标系为 `livox_frame`。`Stereo is NOT SUPPORTED` 或 Wayland 提示通常不影响普通点云显示；应优先查看驱动错误和收包统计。

## 无硬件协议自测

在仓库根目录执行，仅需要 C++17 编译器和 pthread：

```bash
g++ -std=c++17 -O2 -Wall -Wextra -pthread \
  -Icommon/include \
  common/test/protocol_test.cpp common/src/protocol.cpp common/src/device.cpp \
  -o /tmp/mid360_agras_protocol_test
/tmp/mid360_agras_protocol_test
```

通过时输出 `protocol selftest ok`。自测覆盖控制帧编码、CRC、点云和 IMU 包解析、双回波、视场、IPv4 字节序及点云打包；不验证实机网络、固件兼容性或 ROS 2 端到端运行。
