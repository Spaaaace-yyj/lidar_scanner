# LSAO/1 USB 协议

电脑为 USB host，手机为 AOA accessory。仅占用 Google VID `18d1`、PID `2d00/2d01` 的 interface 0，不占用 ADB interface。切换前默认探测 Xiaomi VID `2717` 及小米14实机出现的 `18d1:4e11`，不会探测全部Google设备；其他VID必须显式配置并补充udev权限。

AOA request 51 查询版本、52 写入六个字符串、53 切换；手机重新枚举后电脑 claim bulk IN/OUT。manufacturer=`Spaaaace`、model=`LidarScanner`、version=`1.0`；Android accessory_filter 不绑定 version，以免小版本升级失配。参考 [AOA 官方协议](https://source.android.com/docs/core/interaction/accessories/aoa) 和 [Android USB accessory](https://developer.android.com/develop/connectivity/usb/accessory)。

实时位姿、状态和回放进度各保留最新值，慢USB不会补播这些历史遥测；RPC响应、项目事件和错误仍走可靠有界队列。`view.reset` 清除旧预览及待发遥测，手机每次GLES绘制仅消费最新位姿。此策略不改变LSAO/1字节格式或电脑完整归档。

## 帧

所有整数 **little endian**，连续字节流，USB read/write 边界与消息边界无关。

| 偏移 | 长度 | 内容 |
|---|---|---|
| 0 | 4 | ASCII `LSAO` |
| 4 | 1 | version=1 |
| 5 | 1 | kind |
| 6 | 2 | flags=0 |
| 8 | 4 | session uint32 |
| 12 | 4 | sequence uint32 |
| 16 | 4 | payload length uint32 |
| 20 | length | payload |

| kind | 名称 | 最大 payload | 内容 |
|---|---|---|---|
| 1 | JSON | 2 MiB | UTF-8 控制/事件，禁止 NaN/Infinity |
| 2 | CLOUD_BEGIN | 4096 | JSON `count,stride:16,format:"xyzi-f32le",frame_id` |
| 3 | CLOUD_CHUNK | 32772 | offset uint32 + 最多 32768 bytes |
| 4 | CLOUD_END | 4 | 完整 XYZI bytes 的 CRC32 uint32 |

每点依次 x,y,z,intensity，4 个 IEEE754 float32 LE。count<=120000，手机默认协商80000；chunk offset 从0连续增加，END必须完整且CRC正确才提交显示。旧 session/sequence、丢片或越界不能提交部分点云。坐标保持电脑 map_frame，pose按 x,y,z,qx,qy,qz,qw，无手机端重新建图或坐标改写。

JSON 序列化可在末尾加空白字节，电脑帧恰好匹配 endpoint max packet 时发送 ZLP，避免小控制帧等待缓冲填满。Android 每次读16384 bytes，不能假定一次读完整帧。

## 会话与可靠性

1. 电脑发送 `hello` 事件（包含协议及随机非零 session）。
2. 手机打开 accessory 时可在 session=0 发 `session.hello` 探测；电脑重置传输会话，生成新 session，清除请求缓存，重发 hello。此指令不访问扫描状态机。
3. 手机用新 session 发 `session.open`，params=`{"protocol":1,"max_points":80000}`。
4. 电脑响应并发 `session.ready`，然后 `view.reset`、status、projects、project、settings、replay（如有）、pose/trajectory、当前点云快照。
5. 电脑1秒心跳；手机约2秒 ping。8秒未收到对方数据视为会话断开。手机 I/O 使用专用阻塞线程及独立心跳 watchdog，兼容没有 poll/O_NONBLOCK 语义的 accessory 内核。旧 descriptor 等两个 I/O 线程退出后才关闭并重开，避免新旧 read 同时占用。若系统或主机挂死导致旧 I/O 无法释放，提示拔插 USB；不会不断创建新读线程。

每个普通请求：`{"id":7,"method":"status","params":{}}`。
响应：`{"id":7,"ok":true,"result":{...}}`；失败为 `ok:false,error:{code,message}`。
事件：`{"event":"status","data":{...}}`。

Dart请求ID范围1..1000000；原生保留2147483643（hello探测）、2147483645（open）、2147483646（ping）。电脑每会话缓存最近256个成功响应，同一ID同内容重复请求返回原响应；不同内容拒绝。**断线后不自动重发变更指令**，已发送但无响应的操作结果未知，重新同步电脑状态再操作。新会话清空旧缓存，旧 session 的迟到请求丢弃。

`session.open` / `view.sync` 触发完整同步；其余扫描/项目RPC沿用电脑 Manager。命令成功可能只表示 `accepted:true,operation`，最终结果由后续 status/project/error 事件决定，UI据 operation禁用冲突操作。数据不因手机未收到响应而回滚。

## 队列和优先级

电脑64条控制消息队列 + **一个最新待发点云**；满控制队列断开会话，旧预览可丢弃。当前点云按32 KiB分片，分片之间优先发送控制消息；view.reset/hello取消旧点云分片。手机仅保留一个完成待上传GPU的快照，最多120000点，不传大数组到Dart。轨迹最多12000点，必要时抽稀。

80000×16×4≈**5.12 MB/s** 是点云 payload 估算，不是已测吞吐。大地图只影响电脑归档规模，手机传输/显存点数有界；全量录包、PCD不经过该预览队列。USB慢只降低预览更新，不阻塞原始保存。

支持方法：status、settings.get/update、projects.list、project.info/create/open/rename/trash/export、driver.start/stop/restart、scan.start/stop、pcd.open、replay.open/play/pause/seek/speed/close、files.list、shutdown；另有 ping、view.sync。files.list仅列电脑主目录/项目根目录下文件夹与PCD，最多300项，跳过隐藏项和越界符号链接。所有路径指电脑。status.pcd_path 表示当前打开的电脑 PCD 文件，重连同步时保留；新建、打开项目或切换回放时清除。

`shutdown`是显式关闭电脑服务；普通 USB disconnect / App pause / App exit 不调用它。Qt模式不会创建AOA host，手机模式的本地IPC只允许status探测，不能成为第二控制端。

## 兼容性测试

手机 `protocol/usb_golden.json` 与本仓库 `docs/usb_golden.json` 内容完全相同，Python/Kotlin测试交叉验证request字节、XYZI、分片、CRC、碎片化及坏头重同步。修改协议必须同步两个仓库与fixture，版本不兼容时明确拒绝连接。
