# 长时间扫描的预览延迟

现场现象：约7分钟的大范围扫描后，手机界面操作流畅，但点云、路径和IMU频率显示滞后；录包和Point-LIO输出正常。这不能单凭手机的频率数字判定雷达降频。

## 已确认的代码瓶颈

旧版ROS观察线程同步执行体素地图更新，与IMU和里程计回调共用执行器；应用事件循环每秒4次把地图Python元组转换为NumPy快照。缓存越大，计算和锁竞争越明显。另外USB状态/位姿使用FIFO，Android把每个位姿都提交给GLES Handler；消费较慢时会继续显示旧数据。

新版实时路径为：ROS点云先进入完整归档，再提交独立预览工作线程。预览最多一帧处理中、一帧待处理，过载覆盖待处理帧；地图使用连续点槽，快照直接复制有界数组。预览结果由事件循环发布，ROS回调不等待体素计算或USB。清空/新项目代际检查阻止旧工作结果重新出现。

仅观察频率的雷达与IMU订阅使用 `raw=True`，不再反序列化庞大的CustomPoint数组。Point-LIO和录包仍使用自己的原有订阅。手机显示“IMU观测”指扫描仪观察端实际收到的回调频率，不是对驱动发布频率的独立保证。

USB保留RPC响应、错误、项目操作等可靠消息；位姿/状态/回放进度各保留最新值。手机GLES在每次绘制时取最新位姿，不排队补播所有旧位姿；完整轨迹继续在电脑保存。手机断线继续扫描、Qt模式互斥、PCD及回放功能保留。

## 基准与回归

可在仓库根目录运行：

```bash
PYTHONPATH=src/scanner_backend /usr/bin/python3 scripts/benchmark_preview.py --frames 200
```

固定随机种子、每帧2万点、200×200米量级开阔区域随机点，最终填满35万体素缓存。输出更新/快照耗时P50与P95，不设置跨硬件通用FPS门槛。开发环境同输入20帧对比：旧版满缓存快照约171ms，新版约1.5ms；新版200帧测试快照P50约1.5ms、P95约2.4ms。这些是开发环境CPU微基准，不能当作小米14或现场整机性能。

自动回归额外模拟预览线程完全阻塞：传感器、里程计和应用tick仍可继续；202个输入点全部保存在最终PCD。另覆盖一万次位姿/状态积压、RPC响应保留、缓存更新/复用、清空时旧帧失效。AndroidJVM测试覆盖一万次位姿只消费最新值与项目重置。

## 更新和现场复测

1. 保存并关闭电脑后台，更新电脑仓库后运行 `./build.sh`。
2. 更新手机仓库并安装release APK，不能只断开 `flutter run` 后重开图标；那仍是debug版。安装步骤见手机仓库 `docs/BUILD_UBUNTU.md`。
3. 重做至少10分钟相同路线，记录扫描开始、进入开阔地和结束前的手机地图Hz、绘制FPS、MB/s、接收至显示耗时，以及电脑状态中的 `preview` 指标。
4. 手机“地图Hz”是实际新地图上传渲染次数，与每秒重画同一地图的FPS不同。“接收至显示”仅测手机收到完整点云到提交GPU上传之间的等待，不含电脑和USB的全部端到端延迟。
5. 若仍延迟，保留手机截图/日志和电脑输出，结合MCAP话题频率比较；禁止根据手机观察值直接调整雷达IMU或Point-LIO算法参数。

预览允许抽样和丢弃过时显示帧；完整数据仍走原归档队列。存储写盘队列满时仍按原规则结束并保存项目，不会为保住预览而静默丢弃归档。实际小米14长时间USB性能仍需现场复测。

## 本次交付验证

电脑运行时代码基线：[`47cca7a`](https://github.com/Spaaaace-yyj/lidar_scanner/commit/47cca7aa4c450db0cd8c9a652b3f37af40090c26)。[完整CI](https://github.com/Spaaaace-yyj/lidar_scanner/actions/runs/48803627915)通过65项后台测试、7项构建环境测试、200帧满缓存基准、全部5个Humble包构建、ROS关闭、Qt/VTK操作及真实Point-LIO/MCAP合成输入链路。CI快照耗时P50约1.80ms、P95约1.85ms。

配套手机运行时代码基线：[`8abec57`](https://github.com/Spaaaace-yyj/lidar_scanner_mobile/commit/8abec5792e49f4bacfe5449a408ee8ae7a77ecad)。[AndroidCI](https://github.com/Spaaaace-yyj/lidar_scanner_mobile/actions/runs/48803708145)通过Flutter静态检查、7项Flutter测试、7项原生JVM测试、debug/release ARM64 APK和Android35模拟器三维/界面验收。两端后续文档提交不改变本次已验证运行时代码。
