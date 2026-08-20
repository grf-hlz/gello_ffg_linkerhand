# UR5-CB3 + Linker Hand O6 + FFG（ROS 2 双工作区）融合集成说明

> 更新时间：2026-08-19
> 适用目录：`gello_linkerhand/`、`ros2_hand_ws/`、`ros2_ffg_ws/`  
> 运行平台：Ubuntu + ROS 2 Jazzy + Conda `gello_ffg_linkerhand`

本文按“先理解数据流，再理解代码，最后照步骤启动”的顺序编写。当前默认触觉采集链路已经切换为 O6 矩阵触觉：

> `LinkerHandApi.get_matrix_touch()` 数据 → `/cb_right_hand_matrix_touch`（JSON）→ ROS 2/ZMQ bridge → `hand_touch` → LeRobot `observation.touch`。

现场历史 ROS 日志和 O6 CAN 实现均确认当前手每指矩阵为 `10×4`。代码保存五指原始矩阵，最终 shape 为 `(5,10,4)`，共 200 个 0～255 原始值；指序固定为拇、食、中、无名、小。`/cb_right_hand_matrix_touch_mass` 只包含每指合值，会丢失空间分布，因此不作为数据集触觉来源。

> **2026-07-20 实机状态：** `/cb_right_hand_force` 没有 publisher；`/cb_right_hand_matrix_touch` 有 O6 驱动 publisher，矩阵合值 topic 实测约 58 Hz。融合协议已由 v2 升级为 v3 并接通完整矩阵。启动时必须同时重启 Terminal 1、5、6，旧 bridge/Wrapper 不能与新协议混跑；默认数据集改为 `local/ur5_linkerhand_matrix_touch_dataset`。

> **2026-07-27 采集安全更新：** GELLO 夹爪改作 UR5 暂停/恢复按钮，`Space` 在遥操循环任意状态下都会让 UR5 回到 `[0, -1.57, 1.57, -1.57, -1.57, 0] rad` 并保持暂停。

> **2026-07-28 跟随与原目录恢复修复：** GELLO 1～6 号关节改为 30 Hz 位置专用读取，第 7 号夹爪改为 10 Hz 独立容错读取；夹爪首帧真实数据到达前不会产生按钮事件，避免恢复通信时误暂停 UR5。明确为 `0 Episode / 0 Frame` 的中断数据集会在同一目录原地恢复，不再生成 `.incomplete-*` 目录。软件限频不能修复 USB `error -71` 物理掉线，实机复测前仍必须稳定 FTDI 线缆、Hub 供电和接地。

> **2026-08-03 LeRobot v3 Episode 确认与批次保存：** `Q` 只结束当前 Episode、输出该条轨迹的墙钟采集诊断，并把它留在尚未提交的 buffer；随后按 `K` 才保留、编码并加入当前批次，按 `D` 则只删除这条未提交轨迹，不影响历史 Episode。writer 在按 `K` 后仍保持打开，同一次程序运行内的后续 Episode 会按 v3 规则合并进当前 Parquet/MP4；`Esc` 或正常 `Ctrl+C` 才统一 `finalize()` 整批数据。以后用同一 `repo_id` 启动时，程序会在原数据集目录和下一个 Episode 序号上继续追加。

> **2026-08-19 LeRobot 视频临时帧清理与历史数据修复：** LeRobot 0.4.4 的 `clear_episode_buffer(delete_images=True)` 只清理 `dtype=image`，不会清理本项目两路 `dtype=video` 相机的临时 PNG；删除较长尝试后重录较短 Episode 时，旧尾帧可能被带入 MP4。当前 wrapper 已在按 `D`、录制中断丢弃和续采启动清理三条路径中，等待异步 writer 后显式删除当前 Episode 的所有 `video_keys` 临时目录。已备份并无损重封装修复 `local/ur5_linkerhand_matrix_touch_dataset` 的 Episode 6/13：每路分别移除 `250 + 413` 个未引用尾帧，两路 MP4 总帧数均由 `58,275` 恢复为与 data 一致的 `57,612`，53 条 Episode、schema、动作、状态、触觉和有效画面保持不变；可继续使用同一 `repo_id`，下一条为 Episode 53，新进程按 LeRobot v3 规则写入后续物理分片。

> **2026-08-09 统一遥操仪表盘：** 原来分离的 Pygame 键盘窗口与 ROS/Qt `pressure_diagram` 已在正式主控中收敛为一个可缩放 Pygame 大窗口。窗口直接显示同一份 `RobotEnv` 观测中的 wrist、base、五指 O6 `10×4` 触觉矩阵，并在顶部显示 Episode、录制/待确认状态、GELLO/UR5 跟随/暂停/回位状态、任务名和运行时间；底部按当前状态高亮 `S/Q/K/D/Space/Esc`。正式流程不再启动额外 Qt/ROS 可视化子进程；旧 `--touch-visualizer` 参数仅为命令兼容保留。

> **2026-08-10 GELLO 端口更新：** 当前 GELLO FTDI 固定路径改为 `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0`；本文所有当前启动、校准、授权和排障命令均已同步。历史故障记录中的旧序列号 `FTBTJFYI` 仅作为当时日志证据保留。

> **2026-08-10 Pygame 性能隔离修复：** 首版统一仪表盘把默认 `1600×960` 的两路图像缩放、200 个触觉单元绘制和 `display.flip()` 同步放在控制主循环中；现场一条 `43.207 s` Episode 因此降到 `28.613 fps`、错过 `59` 点（`4.552%`）。当前版本已把唯一 Pygame 窗口迁移到独立、低优先级的 `spawn` 渲染进程；主循环只通过共享内存非阻塞发布最新 wrist/base/touch 快照，锁忙时仅丢弃该次 GUI 更新，绝不等待绘制。按键经小队列回传，`S/Q/K/D/Esc/Space` 语义不变；退出时会打印主循环最慢快照发布耗时和仅属于可视化的丢弃次数。离线隔离测试后又完成两条 30 fps 实机 Episode：分别为 `56.497 s / 1682 帧 / 29.759 fps / 0.767%` 和 `55.098 s / 1640 帧 / 29.763 fps / 0.786%`，最大相邻帧间隔分别为 `42.686 / 42.732 ms`；合计错过 `26/3348` 个采样点（约 `0.777%`），已恢复到改造前 `<1%` 的验收基线。

> **2026-08-10 UR5 启动自动回位：** 显式传入 `--start-joints` 后，主控连接 follower 的第一条硬件指令就是仅针对 UR5 六轴的阻塞式 `moveJ`；默认以 `0.5 rad/s`、`1.0 rad/s²` 的中等速度移动到指定初始关节位，并在最大误差不超过 `0.03 rad` 后才继续初始化相机、GELLO、FFG 和数据集并检查 O6 状态。O6 在该阶段不会收到动作。新 RPC 位于 follower 服务中，更新代码后必须先重启 Terminal 5 的 `launch_nodes.py`。

> **2026-08-05 30 fps 漏帧诊断与优化闭环：** 先用每条 Episode 的单调时钟计数确认原链路实测只有 `19.493 fps`、漏点 `34.752%`；随后依次将两路 PNG 改为 8 线程异步写入、两路相机/机器人并行读取、相机服务后台连续采集最新帧、ZMQ v2 透传 RealSense `frame_number`、重复帧轻量响应、正式链路 RGB-only、双相机新帧门控，并把终端计时刷新限制为 2 Hz。最终三次实测为 `29.752 / 29.795 / 29.787 fps`，综合漏点约 `0.64%`，最大相邻帧间隔约 `42.4 ms`；原来约 `66.9 ms` 的整周期停顿已消除，严重漏帧问题已解决，剩余为操作系统/双相机相位造成的轻微调度抖动。

---

## 0. 先理解整体方案

### 0.1 灵巧手是否能读两种触觉数据

从 `ros2_hand_ws` 内的 SDK 接口看，确实存在两组读取 API：

| 触觉接口 | 数据含义 | ROS 2 topic | 当前用途 |
|---|---|---|---|
| `get_force()` | 法向压力、切向压力、切向方向、接近感应 | `/cb_right_hand_force`，`Float32MultiArray` | 当前 O6 不支持；融合代码不再订阅 |
| `get_matrix_touch()` / `get_matrix_touch_v2()` | 拇、食、中、无名、小指的二维触觉矩阵 | `/cb_right_hand_matrix_touch`，JSON 字符串 | **当前默认方案，写入 `observation.touch`** |

但这里有一个容易误解的地方：**有两套 API，不等于同一只手一定会同时返回两套有效数据。** 官方 ROS 2 驱动会先读取 `touch_type`：

- `touch_type == 1`：创建并发布 `/cb_right_hand_force`；
- `touch_type > 1`：创建并发布矩阵触觉相关 topic；
- `touch_type == -1`：未识别到触觉传感器。

本机只有矩阵 topic，表示驱动走的是 `touch_type > 1` 分支；`touch_type` 来自硬件查询，不是可用 `-p touch_type:=1` 强制覆盖的 ROS 参数。ROS 手驱动内部为了避免一次阻塞 CAN 太久，会按周期调用五个逐指 matrix getter；它们提供的就是 `get_matrix_touch()` 返回的同一组五指矩阵。Conda 端仍不直接创建第二个 SDK 实例，避免抢占 `can0`。

### 0.2 为什么现在分成三个目录

| 目录 | 职责 | 是否被运行时使用 |
|---|---|---|
| `gello_linkerhand/` | UR、GELLO、相机、跨环境 Wrapper、LeRobot 数据采集 | 是，Conda 侧主工程 |
| `ros2_ffg_ws/` | 读取 FFG、标定并映射成 O6 六维目标 | 是，ROS 2 侧手套工作区 |
| `ros2_hand_ws/` | 独占 `can0`，控制 O6，并发布实际关节和触觉 | 是，ROS 2 侧灵巧手工作区 |

`gello_linkerhand` 与两个 ROS 2 工作区之间没有 Python import 或符号链接；它们通过 ROS topic 和本机 ZMQ 端口通信。旧的 `linkerhand-python-sdk/`、`linkerhand_telop_python/` 已删除，不再是运行依赖。

原 `gello_software/` 是 GELLO + 旧夹爪框架的历史基线；融合后的代码已进入 `gello_linkerhand/`，因此该目录已从工作区删除，后续运行不再依赖它。

### 0.3 关键设计判断

1. **CAN 只有一个所有者**：仅 `ros2_hand_ws` 打开 `can0`。Conda 端不直接导入灵巧手 SDK，也不访问 CAN。
2. **手套不能绕过 gello 直控灵巧手**：FFG 原 topic 保持 `/cb_right_hand_control_cmd`；O6 驱动的命令订阅 remap 到 `/gello/right_hand_control_cmd`，中间由 bridge 和 gello follower 接管。
3. **两个 Python 环境隔离**：ROS 2 Jazzy 使用系统 Python 3.12；GELLO、`ur_rtde`、RealSense 和 LeRobot 使用 Conda Python 3.11。
4. **不同设备频率解耦**：UR 控制循环默认 100 Hz；FFG/O6 约 30 Hz；LeRobot 录制严格按 30 fps 的时间栅格取样。
5. **记录实际状态**：`observation.state[6:12]` 来自 O6 实际状态 topic；`action[6:12]` 才是手套给出的目标值。
6. **触觉不允许静默失效**：启用触觉采集时，开始录制前必须收到新鲜、shape 正确的矩阵；录制中矩阵中断会丢弃当前未完成 Episode。
7. **逐条确认、批内合并、批末固化**：按 `Q` 停止当前 Episode 并显示诊断，按 `K` 才加入仍然打开的采集批次，按 `D` 只删除当前未提交 Episode；后续保留的 Episode 复用当前 Parquet/MP4，按 `Esc` 或正常 `Ctrl+C` 时才统一 `finalize()`。
8. **UR5 运动与录制状态解耦**：`Q` 只结束当前 Episode，不自动改变 UR5 运动状态；GELLO 夹爪负责暂停/安全回位后恢复，`Space` 是全局回位并保持暂停命令。
9. **可视化只读、单窗口且进程隔离**：独立 Pygame 进程只消费控制循环已经取得的 wrist/base RGB、矩阵触觉和状态摘要，不打开相机、不导入 ROS、不发布命令，也不改变 LeRobot 数据 schema；GUI 跟不上时只丢可视化更新，不能阻塞控制或采样。

### 0.4 控制流与数据流

```text
ROS 2 Jazzy
  FFG → /cb_right_hand_control_cmd → ros2_hand_bridge.py → ZMQ :6010
                                                               ↓
Conda       GELLO 六关节 ─┐                       FFGGloveAgent(:6010)
                          ├→ CombinedArmHandAgent ←────────────┘
                          │  raw action = [UR 目标6 | O6 目标6]
      GELLO 夹爪 ─────────┤
      Space ──────────────┴→ ArmSafetyController
                              │ 只过滤 UR 前六维；O6 继续使用手套目标
                              ↓
                 RobotEnv / follower ZMQ :6001
                        ↓
                 URWithHandRobot
                   ├→ ur_rtde → UR5-CB3
                   └→ LinkerHandRobot → ZMQ :6012
                                           ↓
ROS 2                /gello/right_hand_control_cmd → O6 驱动 → can0
                                                        │
                    /cb_right_hand_state ───────────────┤
                                                        ↓
                    ros2_hand_bridge.py → ZMQ :6011 → LinkerHandRobot

触觉分支
  当前 O6：/cb_right_hand_matrix_touch → bridge → :6011
           → LinkerHandRobot 恢复 (5,10,4) → LeRobot observation.touch
  /cb_right_hand_matrix_touch_mass 仅用于诊断，不写入数据集

相机分支
  D415(wrist :5000) + D435(base :5001) → RobotEnv ┬→ LeRobot v3.0
                                                    └→ 非阻塞共享内存快照
                                                               ↓
                                                    独立 Pygame 仪表盘进程

可视化分支（只读、进程隔离）
  RobotEnv 的 wrist_rgb / base_rgb / hand_touch / readiness
       + LeRobot Episode 状态 + ArmSafetyController.mode
       → 共享内存/状态队列 → 单一 Pygame 窗口（相机、触觉、状态）
       ← 非阻塞按键队列 ← S/Q/K/D/Space/Esc
```

### 0.5 动作、状态与触觉维度

| 字段 | shape | dtype | 顺序/来源 |
|---|---:|---|---|
| `observation.state` | `(12,)` | `float32` | UR 实际关节 6（rad）+ O6 实际电机值 6（0～255） |
| `action` | `(12,)` | `float32` | GELLO 目标 6（rad）+ FFG/O6 目标 6（0～255） |
| `observation.touch` | `(5,10,4)` | `float32` | O6 五指原始矩阵压力值（0～255） |
| `observation.images.base` | `(480,640,3)` | `video` | D435 全局 RGB |
| `observation.images.wrist` | `(480,640,3)` | `video` | D415 腕部 RGB |

O6 六维顺序固定为：

```text
[thumb_flex, thumb_abad, index_flex, middle_flex, ring_flex, pinky_flex]
```

`observation.touch` 的三个轴固定为：

```text
axis 0 / finger: [thumb, index, middle, ring, little]
axis 1 / row:    0..9
axis 2 / column: 0..3
```

bridge 为了用 JSON/ZMQ 传输，会按 finger-major、row-major、column-major 临时展平为 200 项，并同时发送 `touch_shape=[5,10,4]`；Wrapper 严格核对 shape 后恢复三维。LeRobot 中始终保存三维张量，不做归一化，也不把每指求和。

### 0.6 2026-07-20 现场联调结论

本轮从 bridge、相机、GELLO、UR 和 O6 五条链路逐层定位，已确认的问题和处理结果如下：

| 现象 | 已确认原因 | 处理与当前结论 |
|---|---|---|
| bridge 启动时报 `Context has no such option: HANDLE` | bridge 把 `rclpy.node.Node` 自己的 `self._context` 覆盖成了 `zmq.Context`，`create_timer()` 随后把 ZMQ Context 当成 ROS Context 使用 | ZMQ 成员已改名为 `self._zmq_context`；bridge 可越过 timer 创建并正常运行 |
| 相机 5000/5001 报 `Address already in use` | 上一次启动遗留的相机子进程仍绑定端口 | 清理遗留进程后恢复；相机 launcher 现会监视子进程并在 `Ctrl+C` 时终止、回收全部子进程 |
| 相机终端反复打印 `Timeout in Camera Server`，主控停在初始观测 | 旧日志既可能只是“暂无客户端请求”，也可能掩盖 RealSense 已枚举但不出帧；本次两台相机直接 `wait_for_frames()` 均超时 | 对两台 RealSense 执行硬件复位后直接取帧恢复；代码增加启动预热、6 秒客户端超时、端点化错误和显式关闭。服务空闲不再刷超时日志 |
| `gello_get_offset.py` 出现 `-3001` | `-3001` 是 Dynamixel `COMM_RX_TIMEOUT`；第一次现场原因是 GELLO 主机械臂未上电 | GELLO 上电后可初始化；驱动现要求收到首帧真实关节状态后才报告成功，不再静默退回假驱动 |
| 启用 GELLO 夹爪安全按钮后出现 `-3001/-3002`，UR5 不跟随 | 原先 1～6 号每轮读取位置和速度且请求间隔仅 1 ms，第 7 号又共享总线；同时夹爪首帧超时后的默认值可能在恢复时被误判为一次按压 | 1～6 号改为 30 Hz 位置专用读取，第 7 号改为 10 Hz 独立容错读取；第一帧真实夹爪数据只初始化按钮状态，不触发暂停 |
| 遥操进入 `Start` 数秒后 UR 突然不再跟随，后台报 `SerialException` | 不是 UR5/RTDE 断连；内核日志记录 FTDI `urb status: -71`、USB disconnect/reconnect，GELLO 串口从 `ttyUSB1` 重枚举为 `ttyUSB2` | 使用稳定的 `/dev/serial/by-id/...`；优先处理 USB 线缆、供电 Hub、接地和电磁干扰。驱动连续 5 次读失败或串口异常会把错误抛回主循环并安全停止 |
| 旧 bridge 持续警告缺少 `O6 get_force publisher` | 当前 O6 是矩阵触觉型号，驱动只发布矩阵 topic | 已将 bridge 改订阅 `/cb_right_hand_matrix_touch`；新版应检查 `O6 matrix_touch publisher`，并把 `(5,10,4)` 数据转发到采集链路 |
| 打印 `ROS 2 输入就绪` 后看起来“卡住” | 该行只表示 FFG 与 O6 状态就绪，之后还要读取两路相机、校验 12 维链路并做 UR/GELLO 起始对齐 | 主控现逐阶段打印进度；若停在某一行，可直接定位是相机、follower、GELLO 还是起始对齐问题 |

本轮还只读确认了 UR Dashboard 状态为 `RUNNING`、安全模式为 `NORMAL`、程序处于运行状态。发生停机时 UR follower 的 6001 请求和 RTDE 状态仍正常，因此不能把 GELLO USB 断链误判为 UR 网络断开。

### 0.7 2026-08-03～08-10 可视化与采集闭环

#### 0.7.1 wrist、base、触觉和操作状态统一仪表盘

正式遥操现在只打开一个 Pygame 大窗口，不再让操作者在键盘控制窗和触觉 Qt 窗之间切换焦点：

1. `gello/data_utils/teleop_dashboard.py` 创建默认 `1600×960`、可拖拽缩放的深色仪表盘；上半区并排等宽显示 `WRIST` 与 `BASE`，图像按原始宽高比缩放并保留黑边，不拉伸相机画面；每个面板还显示真实 `frame_number`、缓存年龄和新鲜度颜色；
2. 下半区 `TACTILE MATRIX` 直接读取 `hand_touch`，按 thumb/index/middle/ring/little 展开五个真实 `10×4` 热力图。每指同步显示峰值、40 个 taxel 的总和及平均压力条，右上角显示触觉 `LIVE/NO SIGNAL`、age 和全局 peak；颜色固定按原始 0～255 映射，不会改变入库数值；
3. 顶部右侧显示“当前/下一 Episode 编号、已保留条数、当前 Episode 帧数、READY/RECORDING/REVIEW、FOLLOWING/PAUSED/HOMING/SYNCING、任务名和运行时间”。按 `K` 或 `Esc` 进入耗时的视频编码/finalize 时，主进程通过命令队列通知独立窗口覆盖显示正在保存；即使主进程正在编码，窗口仍能自行刷新；
4. 底部始终列出 `S/Q/K/D/Space/Esc`，并根据待机、录制、待确认状态只高亮当前有意义的采集操作；右侧显示最近按键和距今时间。Pygame 子进程收集按键并通过小队列回传给 `KBReset`，点击窗口关闭按钮与按 `Esc` 使用同一安全退出路径；
5. 首版统一窗口曾在 100 Hz 控制主循环中同步缩放、绘制和 `display.flip()`；默认 `1600×960 @ 30 Hz` 离线单次完整重绘约 `5.81 ms`，现场导致一条 Episode 错过 `4.552%`。当前 `TeleopDashboardProcess` 使用独立 `spawn` 进程拥有全部 SDL/Pygame 操作，并将 nice 值增加 5（降低调度优先级）；主进程不再执行任何绘制；
6. wrist、base 和 touch 使用固定大小共享缓冲区，状态/提示/按键使用小队列。主进程按 `--dashboard-fps` 最多发布同频快照，并以非阻塞方式尝试共享区锁；若渲染进程正读取，立刻丢弃这次可视化更新而不是等待。该丢弃不会改变控制频率、录制 fps、数据 schema、视频内容或 LeRobot 帧数；
7. `keyboard_interface.py` 仍是唯一键盘状态机，`control_utils.py` 只向 GUI 暴露只读状态摘要；窗口异常会让遥操安全停止，但保存提示本身采用 fail-soft，不能阻止 `K/Esc` 编码或数据集 `finalize()`。正常退出会打印主循环最慢共享快照发布耗时和 GUI 更新丢弃次数，后者不是采集漏帧；
8. `run_teleop_linkerhand.py` 不再 source ROS 2 workspace，也不再启动 `pressure_diagram`。触觉数据继续沿原有 ROS 2/ZMQ bridge 进入 `RobotEnv`，因此可视化和 LeRobot 读取的是同一份观测值；`hand_touch_ready` 的录制保护与 GUI 是否成功绘制仍彼此独立。

旧 `--touch-visualizer` 与 `--touch-visualizer-setup` 暂时保留以兼容历史启动脚本；传入时只打印迁移提示，不会再打开第二个窗口。正式命令应删除这两个参数。

#### 0.7.2 Episode 漏帧判断、性能修复与 `K/D` 二次确认

原流程按 `Q` 后直接保存，既无法判断刚采完的轨迹是否漏帧，也没有机会只删除当前坏轨迹。现在的状态流为：

```text
待机 ──S──> 录制中 ──Q──> 待确认
                         ├──K──> 编码并加入当前批次 ──> 待机
                         └──D──> 清理当前 buffer/临时图片 ──> 待机
```

具体实现分为五层：

1. **只读时序诊断**：录制使用 `time.monotonic()` 保存开始时间、每个实际入库帧时间、理想 30 fps 截止点、跨过的截止点数量、最大调度延迟和最大相邻帧间隔。按 `Q` 后只统计当前 Episode，输出墙钟时长、有效墙钟帧率和漏点比例；诊断字段不写入数据集，不改变 LeRobot 的 `fps/timestamp`，也不会复制旧帧补齐；
2. **非阻塞 K/D 状态机**：`keyboard_interface.py` 在 `Q` 后进入橙色待确认状态。`K` 等待异步图片队列完成后调用 `save_episode()`，但保持 writer 打开以继续当前批次；`D` 只清空尚未提交的 Episode buffer 与临时 PNG，不回滚、不改写历史 Parquet/MP4。等待确认时遥操仍运行但禁止再次按 `S`；若直接 `Esc` 或正常 `Ctrl+C`，按防丢数据策略自动保留；
3. **按诊断结果逐步消除瓶颈**：首次实测 `18.878 s / 368 帧 / 19.493 fps / 34.752%`，定位到主线程同步压缩两张 PNG 平均约需 `47.250 ms`，于是改为默认 8 个图片写入线程；随后将 wrist/base 相机读取放到固定线程并与 follower 并行。剩余约 `1.15%～1.76%` 漏点和 `66.9 ms` 间隔进一步定位为请求驱动相机卡在 30 Hz 边界，于是改为相机后台连续采集单帧缓存、ZMQ v2 立即读取最新帧、缓存未变化不重传图像、正式主控只传 RGB，并以两台 RealSense 的真实 `frame_number` 同时前进作为 `add_frame()` 条件；终端 `Time passed` 也限制为 2 Hz；
4. **实机闭环结果**：同一套 30 fps 配置连续三次得到 `486/543/674` 帧，有效帧率 `29.752/29.795/29.787 fps`，漏点 `0.816%/0.549%/0.590%`，综合约 `0.64%`；最大相邻间隔 `42.417 ms`，不再出现接近两个周期的 `66.9 ms` 停顿。当前建议保留标准为漏点率 `<1%`、有效帧率 `≥29.5 fps`、最大相邻间隔 `<50 ms`；超过 `2%`、重新接近 `66.7 ms` 或触觉接触瞬间明显卡顿时按 `D` 重采。
5. **异步仪表盘实机复测**：统一窗口迁移到独立渲染进程后，两条 Episode 分别得到 `1682/1640` 帧，有效帧率 `29.759/29.763 fps`，漏点 `0.767%/0.786%`，最大相邻帧间隔 `42.686/42.732 ms`；两条合计错过 `26/3348` 个采样点（约 `0.777%`），三项指标均通过上述保留标准，确认统一可视化不再造成此前 `4.552%` 的性能回退。

这里所说“解决漏帧”是指已经消除原来由同步写图和请求驱动相机造成的严重、可复现漏帧；诊断仍故意采用严格标准，只要跨过一个理想采样点就会计数，因此操作系统调度和两台非硬同步相机造成的少量亚百分比抖动仍会如实显示，而不会被隐藏成虚假的 30 fps。

---

## Part A：代码修改清单（What / Why / How）

下面路径默认相对 `gello_linkerhand/`。涉及 ROS 2 工作区时会写完整相对路径。

### A.1 跨环境协议与桥接

#### 1. `gello/hand_io.py`

- **What**：集中定义 O6 六关节顺序、`(5,10,4)` 矩阵 schema、五指 JSON 键、ZMQ 端口、消息类型和协议校验；增加 `normalize_matrix_touch()` 与 `coerce_matrix_touch()`。
- **Why**：ROS 2 bridge、手套 Agent、灵巧手 Wrapper 和 LeRobot recorder 必须共享同一份 shape 与指序。旧协议 v2 是 20 维 `get_force`，不能与矩阵消息混跑。
- **How**：协议版本升级为 3；固定 `TOUCH_SHAPE=(5,10,4)`、`TOUCH_DIM=200`；按 `thumb/index/middle/ring/little` 严格检查五个 `10×4` 矩阵，拒绝缺键、错 shape、NaN、Inf、负数和大于 255 的值；ZMQ 展平数据必须携带完全匹配的 `touch_shape`。

#### 2. `ros2_bridge/ros2_hand_bridge.py`

- **What**：提供 FFG 命令、O6 命令、O6 实际状态和完整矩阵触觉的双向 ROS 2/ZMQ 桥。
- **Why**：Conda 不能直接加载 ROS 2 Python；同时必须让 `ros2_hand_ws` 成为 CAN 唯一所有者。
- **How**：
  - 订阅 `/cb_right_hand_control_cmd`，通过 6010 发给 `FFGGloveAgent`；
  - 从 6012 接收 gello 的 O6 目标，发布 `/gello/right_hand_control_cmd`；
  - 订阅 `/cb_right_hand_state` 和 `std_msgs/String` 类型的 `/cb_right_hand_matrix_touch`；
  - 解析 JSON、校验五指 `10×4`、提取 SDK stamp，再通过 6011 发送 200 项展平值、`touch_shape=[5,10,4]` 和 `touch_source=matrix_touch_raw`；
  - 不订阅 `/cb_right_hand_force`，也不用只含五指合值的 `/cb_right_hand_matrix_touch_mass`；
  - ZMQ 使用最新帧语义，避免旧命令排队造成遥操延迟；
  - ZMQ Context 使用独立成员 `self._zmq_context`，不再覆盖 `rclpy.node.Node` 管理的 `self._context`。这修复了 `create_timer()` 阶段的 `AttributeError: Context has no such option: HANDLE`。

#### 3. `ros2_bridge/requirements.txt`

- **What**：声明 bridge 的额外依赖 `pyzmq`。
- **Why**：ROS 2 Jazzy 的系统 Python 默认不一定安装 ZMQ。
- **How**：优先使用 Ubuntu 的 `python3-zmq`，pip 文件仅作备用。

### A.2 Wrapper 与组合控制

#### 4. `gello/agents/ffg_glove_agent.py`

- **What**：将 FFG ROS 输出封装成标准 `Agent`，并由 `CombinedArmHandAgent` 拼接 GELLO 六维和 FFG 六维。
- **Why**：主循环需要一个统一的 12 维 leader action。
- **How**：JSON 消息使用版本、类型、序号和时间戳；接收线程只保留最新目标；未收到真实手套帧时使用安全张手值，但正式启动检查不会把该占位值当成“已就绪”。

#### 5. `gello/robots/linker_hand.py`

- **What**：把 O6 封装为标准六自由度 `Robot`，但不直接访问 CAN。
- **Why**：保留 gello 抽象接口，同时让 ROS 2 手驱动独占硬件。
- **How**：后台线程以约 30 Hz 发送目标，另一个线程接收实际关节、速度和矩阵触觉；严格核对协议中的 `touch_shape`，恢复为 `(5,10,4)`；只有 `matrix_touch_raw` 且 source time 更新时才刷新触觉新鲜度；提供 `hand_bridge_ready`、`hand_touch_ready` 和 age 字段。

#### 6. `gello/robots/ur_with_hand.py`

- **What**：把 UR5 六维与 O6 六维组合成 12 维 follower。
- **Why**：`RobotEnv` 面向单个 `Robot`，需要一个统一接口管理两台执行设备。
- **How**：前六维走 `ur_rtde`，后六维走 bridge；观测拼接实际位置和速度，并透传 `(5,10,4)` 的 `hand_touch` 及健康状态。

#### 7. `gello/robots/ur.py`

- **What**：无夹爪模式只保留 UR 六轴；关节速度读取真实 `getActualQd()`；补充安全关闭。
- **Why**：旧夹爪已拆除，且不能把关节位置误记成速度。
- **How**：退出时执行 `servoStop()`、`stopScript()` 和连接释放；旧夹爪类仍保留供其他任务使用。

#### 8. `gello/agents/gello_agent.py`

- **What**：增加 `GelloArmButtonAgent`：底层读取 GELLO 六关节和第七维夹爪，对控制链仍只输出六关节，并把夹爪闭合沿转换为一次性安全按钮事件。
- **Why**：UR5 follower 已拆除旧 Robotiq 夹爪，但 GELLO 的物理夹爪仍可作为无需离开主臂的暂停/恢复按钮。
- **How**：夹爪位置继续按原标定归一化到 0～1；按下阈值为 `0.65`、释放阈值为 `0.35`，带迟滞和 `0.25 s` 去抖；第 7 号尚未返回首帧真实数据时只输出六轴，不建立按钮状态，首帧到达后无论开合都只初始化状态而不触发。按钮事件不进入 12 维 action，也不改变 O6 手套控制。

#### 9. `gello/dynamixel/driver.py`、`gello/robots/dynamixel.py`

- **What**：把 GELLO 串口初始化和 1～6 号关节运行期断链改为 fail-fast，并将第 7 号夹爪改成独立容错输入。
- **Why**：旧实现会在 torque 设置失败后仍打印 `Successfully initialized`；新增夹爪按钮后若 1～7 号继续共用一次 `GroupSyncRead`，第 7 号偶发超时又会连带作废六轴样本，从而让 UR5 看起来完全不跟随。
- **How**：
  - 真实遥操显式使用 `use_fake_fallback=False`，硬件失败不能静默退回假机器人；
  - 初始化时 torque-disable 必须成功，并在 2 秒内收到首帧真实关节状态才算成功；
  - 正式遥操的 1～6 号关节只读取 `Present Position`，固定上限 30 Hz，不再额外读取未使用的 velocity，也不再以 1 ms 间隔反复压满 57600 波特率总线；
  - 第 7 号夹爪正常时每 `0.1 s` 单独读取；`-3001/-3002` 时保留上次按钮状态、退避到每 `0.5 s` 重试并限频告警，避免坏夹爪反复占用总线；
  - 六轴 warning 现在明确打印 `Dynamixel required IDs (1, 2, 3, 4, 5, 6)`；连续 5 次六轴读取失败或 pyserial 断链仍会保存错误并安全停止；
  - `get_joints()` / `get_positions_and_velocities()` 把后台错误抛回主控制线程，使遥操进入统一的安全停止与清理流程；
  - 当前初始化路径只检查设备是否存在、当前用户是否有读写权限以及端口是否被占用，不再自动杀进程或执行 `sudo chmod`；
  - 运行时启用 GELLO 夹爪按钮时，`start_joints` 仍可只传 UR 六维；第七维只用于按钮，不参与 UR 起始角度解包；
  - `close()` 会停止读取线程并关闭串口。

### A.3 LeRobot 数据采集

#### 10. `gello/utils/control_utils.py`、`gello/env.py`、`gello/utils/arm_safety.py`

- **What**：将 schema 固定为 state 12、action 12、touch `(5,10,4)` 和两路视频；修复中断后的同名 `repo_id` 追加及未保存视频 PNG 的完整清理；为每条 Episode 增加真实墙钟采集诊断；将两路 PNG 改为异步写盘，将相机改成后台持续采集并用真实帧号阻止重复画面入库；增加 UR5 暂停、回安全姿态和平滑恢复的状态机，并向统一仪表盘提供只读状态摘要。
- **Why**：旧夹爪/旧触觉 schema 不能混写；同时 LeRobot v3 的 writer 需要在整批采集结束时显式 `finalize()`，否则 Parquet 可能缺少 footer，但每条 Episode 都提前 `finalize()` 又会破坏批内文件合并。原实现还在采集主线程内同步压缩两张 PNG，并让 30 fps 录制逐次阻塞等待恰好 30 Hz 的两路相机，完全没有调度余量。机械臂暂停与恢复也不能直接在高频循环中瞬间切换目标。
- **How**：
  - `TOUCH_NAMES=[finger,row,column]` 声明三个轴，五指语义顺序固定为拇、食、中、无名、小；
  - 每帧保持三维 shape，验证有限值和 O6/触觉的 0～255 范围；
  - 100 Hz 控制循环按理想时间栅格降采样为 30 fps；
  - 新建和续采数据集默认都启用 8 个 LeRobot 图像写入线程（两路相机各按 4 个配置），主循环只入队；`K`、`D`、异常清理和退出时会先等待队列完成，保证不会在图片尚未写完时编码或删除；由于 LeRobot 0.4.4 自带清理只遍历 `image_keys`，wrapper 会额外删除当前 Episode 的全部 `video_keys` 临时 PNG 目录，避免删除后重录混入旧尾帧；
  - 两个相机服务各自在后台持续执行 `wait_for_frames()` 并只缓存最新帧；wrist/base 客户端分别使用固定的单工作线程并行轮询缓存，同时主线程读取 follower，保持 ZMQ socket 的线程亲和性；
  - 相机 v2 响应携带 RealSense color frame 的 `frame_number`、硬件时间戳和服务端序号；缓存未变化时只返回轻量标记，主控复用本地数组，不再次传输整张图；
  - 正式采集要求 wrist/base 两个 `frame_number` 都比上一条已保存帧前进才调用 `add_frame()`；相同帧只等待下一轮，绝不复制旧图补齐 30 fps，元数据缺失时拒绝开始，录制中帧号回退或丢失则丢弃当前 Episode；
  - `Time passed` 终端显示最多刷新 2 Hz，不再在每个控制周期强制刷新终端；
  - 每次实际保存帧时只用 `time.monotonic()` 记录内存计数，按 `Q`/`Esc` 后输出墙钟时长、有效帧率、错过采样点、最大调度延迟和最大相邻帧间隔；这些诊断不写入数据集、不复制旧帧，也不改变 LeRobot 的名义时间戳；
  - 追加已有数据集前核对 fps、dtype、shape 和 names；
  - 同一 `repo_id` 使用进程级文件锁，第二个采集进程会明确拒绝启动，避免并发写坏数据；
  - 按 `Q` 只停止采样、输出当前 Episode 诊断并进入非阻塞确认状态；按 `K` 才执行 `save_episode()`，按 `D` 则清空当前 buffer，并在异步写入结束后删除两路视频临时图片；已经 finalize 的历史 Parquet/MP4 不受影响，确认前禁止按 `S` 开始下一条；
  - `get_dashboard_status()` 只返回 recorder mode、当前/下一 Episode、已保留条数、帧数、目标 fps 和任务名，不把 dataset 或 buffer 暴露给 GUI；`K`/`Esc` 编码期间通过共享键盘接口显示阻塞操作遮罩；
  - 按 `K` 保存后保持当前 writer 打开，同一程序批次内的 Episode 按 LeRobot v3 容量阈值自动合并到当前 Parquet 和两路 MP4；
  - 按 `Esc` 或正常 `Ctrl+C` 时统一关闭 writer 并 `finalize()`；以后以同一 `repo_id` 重启时仍打开原数据集目录，从下一个 Episode 继续，新批次使用目录内的下一个物理文件而不覆盖旧批次；
  - 若退出时 Episode 尚未完成，删除其 buffer、普通图片和两路视频临时 PNG；续采启动也会先清理下一个 Episode 编号可能残留的视频目录。如果上次只留下明确的 `total_episodes=0` 且 `total_frames=0` 半成品，则只清理该零帧目录并在相同路径原地恢复，不改名、不创建 `.incomplete-*`；
  - `ArmSafetyController` 使用 `FOLLOWING / PAUSED / RESETTING / SYNCING` 状态；回位和恢复衔接阶段默认每周期每关节最多变化 `0.015 rad`，避免恢复跟随时从 home 瞬跳到 GELLO 当前姿态；
  - 录制保存的是安全状态机过滤后、实际发给 follower 的 action；启用触觉时，矩阵未就绪则拒绝开始，录制中断则清空当前 Episode buffer。

#### 11. `experiments/run_teleop_linkerhand.py`

- **What**：融合遥操和采集主入口；增加 UR5 启动自动回位、FFG/O6 状态及 `matrix_touch` 启动检查、分阶段启动日志、GELLO 起始对齐保护、GELLO 夹爪安全按钮、全局空格回位、统一 Pygame 仪表盘和统一关闭流程。
- **Why**：任何一路仍是默认值时开始采集，都会产生看似合法但实际错误的数据；结束 Episode 后调整桌面时，UR5 也必须能与 GELLO 解耦并保持，而恢复时不能突然追赶主臂。
- **How**：
  - 纯遥操只要求 FFG + O6 状态；启用保存且未指定 `--no-touch` 时，再要求 `hand_touch_ready`；
  - 正式遥操相机客户端使用最新缓存模式且只请求 RGB；depth 仍可供旧客户端/相机诊断使用，但不再序列化到采集主控；
  - 显式传入 `--start-joints` 时，连接 follower 后立即发送专用 `move_arm_to_joint_state` RPC；follower 只调用 UR RTDE `moveJ`，不等待或命令 O6，也不先创建相机、GELLO、FFG 和数据集客户端；
  - 启动 `moveJ` 默认速度 `0.5 rad/s`、加速度 `1.0 rad/s²`，可分别用 `--startup-arm-speed-rad-s` 和 `--startup-arm-acceleration-rad-s2` 调整；CLI 将上限限制为 `1.0 rad/s` 和 `2.0 rad/s²`，最终最大关节误差超过 `0.03 rad` 就停止启动；
  - UR5 到位后依次打印“ROS 2 输入就绪”“读取两路相机与 follower 初始观测”“校验 12 维控制链路”“校验并微调 UR5 与 GELLO 起始目标”，便于定位卡在哪一层；
  - GELLO 起始检查只作用于前六维，最大允许偏差为 `0.5 rad`；插值步数使用 `ceil(max_error / 0.01)`，每步不超过 `0.01 rad`，并排除重复发送起点；
  - GELLO 夹爪首按时锁住 UR5 当前六关节；再次按下时先限速回到 `[0, -1.57, 1.57, -1.57, -1.57, 0]`，到位后再限速衔接 GELLO 当前目标并恢复直接跟随；
  - `Space` 优先级最高：无论正在跟随、暂停、回位、衔接还是录制，都会改为回上述安全姿态并在到位后保持暂停；自动运动过程中再次按 GELLO 夹爪会立即取消自动过程并原地暂停；
  - Pygame 键盘接口启动时用 `spawn` 创建独立仪表盘进程；控制循环传入最新 `obs`、LeRobot 状态摘要和 `ArmSafetyController.mode` 时只执行限频、非阻塞的共享快照发布，不再调用任何绘制 API；
  - 正式入口不再调用 `TouchVisualizerProcess` 或启动 `pressure_diagram`。旧 `--touch-visualizer` / `--touch-visualizer-setup` 只用于兼容历史命令并打印弃用提示；
  - 异常时打印 `[run_teleop] ❌ 遥操已安全停止` 并向上抛出，`finally` 关闭 leader、follower 的 ZMQ 客户端和全部相机客户端；Terminal 5 的 follower 服务仍按停止顺序单独退出。

#### 11.1 `gello/data_utils/teleop_dashboard.py`、`gello/data_utils/keyboard_interface.py`

- **What**：把原来只显示纯色的 `800×800` 键盘窗口升级为默认 `1600×960` 的可缩放多面板仪表盘，同时保持原 `KBReset.update()` 状态机和按键返回值兼容；2026-08-10 又将整套 Pygame/SDL 绘制迁移到独立低优先级进程。
- **Why**：分离的 Pygame 与 Qt 窗口会争抢键盘焦点，操作者也无法在同一视线内同时确认相机方向、触觉接触、Episode 和 UR5/GELLO 安全状态；但首版统一窗口同步占用控制主线程，现场把一条 30 fps Episode 降到 `28.613 fps / 4.552%` 漏点，因此“单窗口”和“采样关键路径隔离”必须同时满足。
- **How**：`TeleopDashboard` 保留为纯渲染器，`TeleopDashboardProcess` 通过 `spawn` 独占 Pygame；两张 `(480,640,3)` RGB 和 `(5,10,4)` touch 使用 multiprocessing 共享缓冲区，生产者只做非阻塞锁尝试，冲突就丢 GUI 更新；状态、保存遮罩和按键走有界小队列。相机仍按宽高比 letterbox，触觉仍显示五指 heatmap/统计；窗口关闭转成 `Esc`，子进程异常会触发主控安全停止，提示绘制失败则不阻断数据保存。正常关闭打印最大快照发布耗时和可视化丢弃数，便于现场确认隔离效果。

#### 12. `experiments/launch_nodes.py`

- **What**：增加 `ur_linkerhand` follower 入口和 bridge 参数。
- **Why**：让 UR/O6 组合机器人继续使用 gello 原有 ZMQ robot service。
- **How**：Conda 进程仅控制 UR 并连接 6011/6012，不导入 `rclpy`、`python-can` 或官方手 SDK；保留 `--mock`、`--no-touch`。

### A.4 测试、脚本与说明

#### 13. `tests/test_hand_io.py`

- **What**：覆盖协议 v3、五指顺序、矩阵 shape 和数值范围。
- **Why**：指序或行列转置会悄悄改变触觉空间语义，必须有确定性测试。
- **How**：验证正确 JSON 按 finger/row/column 顺序展平，并拒绝缺指、`10×4` 之外的 shape、NaN、Inf、负数、超过 255 以及错误的 `touch_shape`。

#### 14. `tests/test_ros2_hand_wrappers.py`、`tests/test_ros2_hand_bridge_matrix.py`

- **What**：用随机本地端口模拟 FFG、O6 telemetry、O6 command，并增加 ROS `String` → bridge → ZMQ Wrapper 的矩阵集成测试。
- **Why**：无硬件也要验证协议 v3、三维恢复、readiness 和跨 ROS/Conda 边界的数据顺序。
- **How**：Conda 测试直接验证 ZMQ 双向通信；系统 Python 测试创建临时 ROS 节点发布五指 JSON，并确认 Wrapper 收到的 shape 和 200 个值完全一致。

#### 15. `tests/test_camera_background_protocol.py`、`tests/test_lerobot_schema.py`、`tests/test_lerobot_append.py`、`tests/test_lerobot_recording_diagnostics.py`、`tests/test_robot_env_parallel_cameras.py`、`tests/test_arm_safety.py`、`tests/test_teleop_dashboard.py`

- **What**：使用已安装的 `lerobot` 创建临时 v3 数据集，并用本地 ZMQ 假相机验证后台采集、帧元数据、RGB-only、重复帧门控、schema、同批 Episode 文件合并、原目录续采、0 Episode 中断恢复、墙钟采集诊断、纯 NumPy 的 UR5 安全状态机，以及 dummy SDL 下的统一仪表盘完整渲染、缩放、独立进程生命周期、共享快照和按键回传。
- **Why**：schema 与中断恢复不能只靠静态字典推测；暂停、回位、恢复过程也必须证明单周期关节变化受限且不会修改 O6 action。
- **How**：确认 12/12/`(5,10,4)`、轴 names、两路 480×640×3 视频和 30 fps；验证无客户端请求时相机仍抓帧、重复轮询复用客户端缓存、RGB-only 不返回 depth、旧协议仍等待并返回新 RGB+depth、元数据正确进入 `RobotEnv`、相同双相机帧号不会写入且缺元数据拒绝开始；验证 2 Hz 终端刷新、默认 8 线程异步写图及安全关闭；实际编码并验证同批合并、原目录续采、K/D、零帧恢复、同名并发拒绝；覆盖墙钟漏点判断、UR5 安全状态机和 GELLO 通信保护。

#### 16. `gello/cameras/realsense_camera.py`、`gello/zmq_core/camera_node.py`、`experiments/launch_camera_nodes.py`

- **What**：让两路 RealSense 在服务绑定前完成预热，随后由独立线程持续抓取最新 frameset；增加 v2 帧元数据/轻量缓存协议、有界请求、明确错误、父子进程监视和完整清理。
- **Why**：请求驱动的 `wait_for_frames()` 会把主控锁在相机 30 Hz 边界，偶尔直接跨成约 66.9 ms；旧服务还会把空闲等待打印成超时，设备枚举成功但不出帧时主控会无限等在第一次观测，异常退出也可能留下占用端口的孤儿进程。
- **How**：
  - 每个子进程先读取一帧 RGB/depth，成功后才绑定对应端口；预期日志包含 `Camera warmup passed` 和两种 shape；
  - 服务启动后即使没有客户端也持续采集，只保留最新 RGB/depth 和帧元数据，不建立无界队列；
  - 新客户端可请求“立即返回最新帧”；若服务端序号未变化，仅返回 `unchanged` 和元数据。正式采集设置 `include_depth=False`，因此新帧也只序列化 RGB；
  - 旧客户端只发送 `img_size` 的协议仍会等待下一张新帧并收到原有 `(rgb, depth)` tuple；
  - 客户端设置 `SNDTIMEO` / `RCVTIMEO=6000 ms` 与 `LINGER=0`，超时错误包含具体 `tcp://host:port`；
  - 服务端空闲的 1 秒轮询不再打印错误，真实相机读取异常会以结构化错误返回客户端；
  - 父进程监视子进程意外退出；`Ctrl+C` 后 terminate/join 子进程；相机、socket 和 ZMQ Context 都有显式 `close()`。

#### 17. `tests/test_dynamixel_disconnect.py`

- **What**：增加 GELLO 串口断链回归测试。
- **Why**：本轮实机 FTDI USB 重枚举暴露了后台线程失败没有及时传递到控制线程的风险。
- **How**：分别模拟 pyserial 异常和连续 5 次 `-3001`，验证读取线程停止且主线程收到明确异常。

#### 18. `scripts/setup_can.sh`、`requirements.txt`、`README.md`

- **What**：提供 CAN 初始化、Conda 依赖声明和新入口提示。
- **Why**：避免把 sudo 密码写进 SDK 配置，也避免使用者按旧夹爪流程启动。
- **How**：CAN 以 1 Mbps 手动拉起；Conda requirements 不引入 ROS 2 依赖；README 指向本文档。

### A.5 ROS 2 工作区与删除项

矩阵采集与 CAN 链路**没有改写** `linker_hand_sdk` 驱动或 `ros2_ffg_ws`：现有驱动已根据 `touch_type` 从 O6 读取五指矩阵并发布 `/cb_right_hand_matrix_touch`，融合层订阅并严格校验该 topic 即可，无需再创建 SDK/CAN 连接。统一仪表盘只读取 bridge 已经送入 Conda `RobotEnv` 的 `(5,10,4)` 矩阵，不在 ROS 2 工作区增加节点、订阅者或控制 publisher。

| 删除项 | 删除原因 | 当前替代 |
|---|---|---|
| 顶层 `gello_software/` | 原 GELLO + 旧夹爪历史基线，运行时无链接关系 | `gello_linkerhand/` |
| 顶层 `linkerhand-python-sdk/` | 旧 Conda 直连 CAN 路线 | `ros2_hand_ws/` |
| 顶层 `linkerhand_telop_python/` | 旧 FFG 工作区 | `ros2_ffg_ws/` |
| `gello_linkerhand/ros2_bridge/ffg_zmq_bridge.py` | 只能单向转发 FFG | `ros2_hand_bridge.py` |

原 `gello_software/` 已删除，不是新流程的运行依赖。

---

## Part B：依赖与环境配置指南

### B.1 环境边界

| 环境 | 运行内容 | 不应安装/运行的内容 |
|---|---|---|
| Conda `gello_ffg_linkerhand` | GELLO、UR、相机、ZMQ Wrapper、LeRobot | 不 source ROS，不直接打开 CAN |
| ROS 2 Jazzy（`ros2_env`） | O6 驱动、FFG 节点、bridge | 不运行 `ur_rtde` 或 LeRobot 主控 |

不要在同一个终端里同时保留 Conda 和 ROS 2 环境。每个终端按 Part C 的初始化状态执行。

### B.2 Conda `gello_ffg_linkerhand`

当前机器已核对的核心包包括：Python 3.11、`lerobot 0.4.4`、`torch 2.8.0`、`ur_rtde 1.6.3`、`pyrealsense2`、`pyzmq` 和 `pygame 2.6.1`。

先只安装本项目本身，不重新解析整套依赖：

```bash
conda activate gello_ffg_linkerhand
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python -m pip install -e . --no-deps
```

检查核心 import：

```bash
python -c "import lerobot, pygame, torch, zmq, pyrealsense2, rtde_control; print(lerobot.__version__, pygame.version.ver)"
```

只有确实缺包时再补对应项：

```bash
python -m pip install "lerobot==0.4.4" pygame pyzmq ur-rtde pyrealsense2 torch
```

Conda 环境不需要 `rclpy`、`python-can`、`python-can-candle`，因为 CAN 已移交给 ROS 2 工作区。

### B.3 ROS 2 Jazzy

先退出 Conda，再激活 ROS 2：

```bash
conda deactivate
ros2_env
python3 --version
```

O6 CAN 驱动和 bridge 的系统依赖：

```bash
sudo apt update
sudo apt install -y can-utils python3-can python3-zmq python3-numpy python3-yaml python3-serial python3-pexpect
```

当前正式采集可视化完全运行在 Conda Pygame 中，**不再需要**为主控安装系统 Python 的 PyQt5/pyqtgraph，也不再从 Conda 主控 source `ros2_hand_ws/install/setup.bash`。ROS 2 工作区自带的 `pressure_diagram` 只作为独立 SDK 调试工具保留，不属于正式启动流程。

FFG 的 Python 依赖在 `ros2_ffg_ws/src/requirements.txt`。先检查现有环境；缺失时再安装：

```bash
python3 -c "import anytree, colorama, loguru, lxml, numpy, serial, scipy, transforms3d, trimesh, yaml, zmq"
```

若系统 Python 受 PEP 668 管理，优先使用系统包；确需 pip 时再执行：

```bash
python3 -m pip install --break-system-packages \
  -r /home/xiaohei/gello_ffg_linkerhand/ros2_ffg_ws/src/requirements.txt \
  -r /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand/ros2_bridge/requirements.txt
```

不建议无条件安装 `ros2_hand_ws` 的完整 requirements，因为其中还包含 GUI、MediaPipe、仿真和 wandb 等本流程不使用的组件。

### B.4 编译两个 ROS 2 工作区

```bash
conda deactivate
ros2_env
cd /home/xiaohei/gello_ffg_linkerhand/ros2_hand_ws
colcon build --symlink-install
```

```bash
conda deactivate
ros2_env
cd /home/xiaohei/gello_ffg_linkerhand/ros2_ffg_ws
colcon build --symlink-install
```

验证入口：

```bash
source /home/xiaohei/gello_ffg_linkerhand/ros2_hand_ws/install/setup.bash
source /home/xiaohei/gello_ffg_linkerhand/ros2_ffg_ws/install/setup.bash
ros2 pkg executables linker_hand_ros2_sdk
ros2 pkg executables linkerhand_retarget
```

至少应看到：

```text
linker_hand_ros2_sdk linker_hand_sdk
linkerhand_retarget handretarget
```

### B.5 设备权限与 CAN

FFG 与 GELLO 的 USB 串口通常都属于 `root:dialout`。现场诊断时当前用户尚未加入 `dialout`；设备重插后 udev 会恢复默认的 `0660` 权限，即使前一次执行过 `chmod 666` 也会再次失去访问权。永久修复为：

```bash
sudo usermod -aG dialout xiaohei
```

执行后必须注销桌面会话并重新登录，再确认：

```bash
groups xiaohei
ls -l /dev/serial/by-id/
```

在重新登录前，临时调试可以对实际设备授权：

```bash
sudo chmod 666 /dev/ttyUSB0
sudo chmod 666 /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0
```

GELLO 正式命令始终使用 `/dev/serial/by-id/...FTAOEW7T...`，不要固定写 `/dev/ttyUSB1` 或 `/dev/ttyUSB2`。FTDI 重插后内核编号会变化，但 `by-id` 软链接会跟随新编号。

CAN 在启动 O6 前由 `scripts/setup_can.sh` 拉起。任何 `.env` 或 SDK 配置中都不需要保存 sudo 密码。

### B.6 USB 实物拓扑与推荐接法

本节中的“电脑 USB 3.0 长方形接口”正确名称是 **USB-A 3.0**，不是 USB-B。GELLO 设备端虽然是 USB-C，但当前 FTDI 实际按 USB 2.0 `480M` 枚举，因此可以用优质的 USB-A → USB-C **数据线**直连电脑；不能使用只能充电的线。

2026-07-22 本机 `lsusb -t` 实测拓扑为：

| 设备 | 路径/上层 | 协商速率 | 判断 |
|---|---|---:|---|
| D415 | `4-1`，主机端口直连 | `5000M` | 正常 USB 3 |
| D435 | `4-2.2`，经一层 USB 3 Hub | `5000M` | 当前带宽正常 |
| O6 / PCAN-USB | `1-1.3`，Genesys USB 2 Hub | `12M` | 对 CAN 适配器属正常 |
| GELLO / FTDI | `1-1.4`，与 PCAN 共用 Hub | `480M` | 带宽足够，但曾在此路径发生 `-71` 断链 |
| 鼠标接收器 | USB 2 Hub | `12M` | 低带宽 |

FFG 未接入这次历史快照，但它也是低带宽 USB 串口设备。当前实物接线已调整为“两台 RealSense 和 FFG 分别直连电脑，GELLO/O6/鼠标使用独立供电拓展坞”，推荐分配如下：

| 物理接口 | 推荐设备 | 原因 |
|---|---|---|
| 电脑 USB-A 3.0 #1 | D415 腕部相机 | 高带宽，且线缆会随机械臂运动，直连更稳定 |
| 电脑 USB-A 3.0 #2 | D435 全局相机 | 与 D415 分开直连，避免两路 RealSense 共享拓展坞的带宽和供电 |
| 电脑 USB-A 3.0 #3 | FFG 接收器 | 与 FTDI/PCAN 分开，减少低速 USB 设备批量重枚举时的相互影响 |
| 电脑 USB-C | 外接显示器 | 保持当前接法 |
| 拓展坞 USB-A 数据口 | O6 / PCAN-USB | 低带宽 CAN 适配器，可与其他低带宽设备共享 Hub |
| 拓展坞 USB-C **下行数据口** | GELLO | 必须确认该口支持 USB 数据，不能插 `PD IN`/充电专用口 |
| 拓展坞 USB-A 数据口 | 鼠标接收器 | 低带宽，放在拓展坞不占用电脑直连接口 |

连接图：

```text
电脑 USB-A 3.0 #1 ── D415
电脑 USB-A 3.0 #2 ── D435
电脑 USB-A 3.0 #3 ── FFG
电脑 USB-C         ── 外接显示器

拓展坞（HOST/上行数据线仍须接电脑；另接独立电源）
  ├── USB-A O6 / PCAN
  ├── USB-C GELLO
  └── USB-A 鼠标接收器
```

D415 和 D435 现在都直连电脑，符合 RealSense 在多相机和带宽压力场景下优先使用主机独立端口的建议；两条相机线仍应尽量短且质量可靠：[RealSense D400 多相机指南](https://dev.realsenseai.com/docs/multiple-depth-cameras-configuration/)、[D400 系列数据手册](https://dev.realsenseai.com/download/42003/)。

**拓展坞建议始终接独立电源。** 虽然 O6/PCAN、GELLO FTDI 和鼠标都不需要高带宽，但它们会共享拓展坞的 5V 电源和上行链路；本机历史上又出现过 FTDI `error -71` 以及多个低速 USB 设备成批断开。独立供电可以减少电脑端口供电不足、负载瞬态和线缆压降造成的重枚举风险。USB-IF 对自供电 Hub 的要求也是在负载下维持合规的下行 VBUS，而总线供电 Hub 可用功率受上行口限制：[USB-IF Hub 供电说明](https://www.usb.org/sites/default/files/USB_Upstream_Facing_Port_Powered_Hub_White_Paper_0.9.pdf)。

使用拓展坞原装电源，或使用电压/PD 协议匹配且额定功率不低于厂家要求的电源；建议先给拓展坞供电，再连接其电脑 `HOST`/上行数据线和设备，并在整段遥操/采集期间保持供电。独立电源不能代替这条上行数据线。这里的独立电源只负责 USB Hub 和接口侧供电，不能替代 O6、GELLO 执行器本身所需的专用电源。独立供电也不会增加 USB 带宽，不能修复坏线、松动接头、劣质 Hub 芯片或接地干扰；若仍出现 `-71`/批量断开，应优先更换 GELLO 数据线或让 GELLO 使用单独的可靠有源 Hub/主机控制器。

重新接线并把所有设备上电后检查：

```bash
lsusb -t
journalctl -kf | rg --line-buffered 'FTDI|disconnect|reset|-71|usb'
```

验收标准：

- D415 和 D435 都显示 `5000M`；任一相机显示 `480M` 都代表已降级到 USB 2，需换端口或线缆；
- GELLO FTDI 显示 `480M` 正常，PCAN 显示 `12M` 也正常；FFG 按其 USB 串口芯片显示 `12M` 或 `480M` 均不构成相机带宽异常；
- 持续运行时内核日志不再出现 `-71`、`USB disconnect`、相机 reset 或重枚举；
- 用束固定 USB 接头并做应力释放；USB 数据线不与 GELLO/O6 电机电源线、UR5 动力线长距离并行捆扎。

### B.7 数据集兼容性

以下数据不能使用同一个 `repo_id` 追加：

- 原夹爪版：state/action 7 维；
- 上一版 ROS 融合：touch 6 维摘要；
- 旧方案：touch 20 维 `get_force`；
- **当前默认方案：touch shape 为 `(5,10,4)` 的矩阵**；
- `--no-touch` 方案：没有 `observation.touch`。

代码会在追加前检查 schema 并拒绝混写。不要手工修改旧数据集 metadata 来绕过检查。

---

## Part C：完整操作与启动步骤

正常运行需要 **6 个长期终端**：3 个 ROS 2 终端和 3 个 Conda 终端。另开一个诊断终端是可选项。

本机实物参数已经确认，后续命令直接使用以下值：

| 设备 | 当前参数 |
|---|---|
| UR5-CB3 | `192.168.12.111` |
| GELLO | `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0` |
| FFG 右手接收器 | `/dev/ttyUSB0` |

### C.1 第一次启动前确认设备

```bash
ip -brief link
ls -l /dev/serial/by-id/
rs-enumerate-devices -s
```

当前相机脚本中的序列号映射是：

- D415 wrist：`204222068556` → TCP 5000；
- D435 base：`239122070951` → TCP 5001。

实物序列号不一致时，先修改 `experiments/launch_camera_nodes.py` 的 `CAMERA_MAP`，不要带着错误相机映射开始采集。

### Terminal 1：ROS 2 双向 bridge（最先启动）

初始状态：退出 Conda，只激活 ROS 2 Jazzy。

```bash
conda deactivate
ros2_env
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python3 ros2_bridge/ros2_hand_bridge.py
```

正常时会看到 6010、6011、6012 三个端口以及 `touch(matrix)=/cb_right_hand_matrix_touch`。此时 O6 和 FFG 尚未启动，短暂提示缺少 `O6 matrix_touch publisher` 等连接属于正常现象。协议已升级到 v3，必须停止所有旧 bridge/Terminal 5/Terminal 6 后再按顺序重启。

### Terminal 2：Linker Hand O6 ROS 2 驱动

初始状态：退出 Conda，激活 ROS 2，并 source `ros2_hand_ws`。

```bash
conda deactivate
ros2_env
source /home/xiaohei/gello_ffg_linkerhand/ros2_hand_ws/install/setup.bash
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
```

先让手和机械臂周围无人员、无障碍物，再拉起 CAN：

```bash
bash scripts/setup_can.sh can0 1000000
```

启动 O6：

```bash
ros2 run linker_hand_ros2_sdk linker_hand_sdk --ros-args \
  -p hand_type:=right \
  -p hand_joint:=O6 \
  -p is_touch:=true \
  -p can:=can0 \
  -p modbus:=None \
  -r /cb_right_hand_control_cmd:=/gello/right_hand_control_cmd
```

最后一行 remap 不能省略。否则 FFG 会绕过 gello 直接命令 O6，同时 bridge 发送的策略/回放命令无法可靠接管。

启动日志要留意 `touch_type`。当前实机走矩阵触觉分支，ROS 图中必须出现 `/cb_right_hand_matrix_touch` publisher；没有 `/cb_right_hand_force` 是硬件类型决定的正常结果。bridge 的 matrix subscription 也会触发手驱动持续读取五指矩阵。

### Terminal 3：FFG 右手套 retarget

初始状态：退出 Conda，激活 ROS 2，并 source `ros2_ffg_ws`。

```bash
conda deactivate
ros2_env
source /home/xiaohei/gello_ffg_linkerhand/ros2_ffg_ws/install/setup.bash
sudo chmod 666 /dev/ttyUSB0
```

首次运行或重新佩戴后标定：

```bash
ros2 run linkerhand_retarget handretarget --ros-args \
  -p ports:="[/dev/ttyUSB0]" \
  -p auto_scan:=false \
  -p calibration:=true
```

已有可靠标定缓存且佩戴位置未变时，可把 `calibration` 改为 `false`。不确定串口时可临时自动扫描：

```bash
ros2 run linkerhand_retarget handretarget --ros-args \
  -p auto_scan:=true \
  -p calibration:=true
```

`ros2_ffg_ws` 的 `base_config.yml` 应保持：

```yaml
system:
  motion_type: linkerforce
  robotname_r: o6
```

### Terminal 4：D415 + D435 相机服务

初始状态：只激活 Conda，不 source ROS。

```bash
conda activate gello_ffg_linkerhand
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand/experiments/launch_camera_nodes.py
```

两个子进程都应先预热成功，再绑定服务。正常日志类似：

```text
[launch_camera_nodes] camera protocol v2: /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand/gello/zmq_core/camera_node.py
Camera warmup passed for device 204222068556: rgb=(480, 640, 3), depth=(480, 640, 1)
Camera Server Binding to tcp://127.0.0.1:5000, Camera: RealSenseCamera(...)
Starting camera server on port 5000 for device 204222068556
Camera background capture started: RealSenseCamera(device_id=204222068556)
Camera warmup passed for device 239122070951: rgb=(480, 640, 3), depth=(480, 640, 1)
Camera Server Binding to tcp://127.0.0.1:5001, Camera: RealSenseCamera(...)
Starting camera server on port 5001 for device 239122070951
Camera background capture started: RealSenseCamera(device_id=239122070951)
```

两台相机的日志顺序可能互换。出现 `Camera background capture started` 后，即使没有客户端请求也会在后台持续取帧，但终端保持安静；不应再周期性打印空闲 `Timeout in Camera Server`。若预热或后台采集报 `Frame didn't arrive within 5000`，按附录 C 的 RealSense 步骤处理，不能继续启动主控。

首行的路径和 `v2` 都必须与当前根目录一致。本轮功能先在实验副本 `/home/xiaohei/gello_ffg_linkerhand_visual` 中开发和实机验证，2026-08-05 再同步回当前 `/home/xiaohei/gello_ffg_linkerhand`；Conda 的 editable install 原本就指向当前 `gello_linkerhand/`，所以源码同步后无需重新安装，两边当前都支持 v2。此前报 `Can't parse 'dsize'`，是因为 5000/5001 上仍运行着同步前启动的旧服务，它把 Terminal 6 的新版协议字典误当成了 `cv2.resize()` 的 `dsize`。launcher 现会强制加载自身目录旁的 `gello` 并打印源码路径；切换项目根目录时仍须先停止 Terminal 6 和全部相机进程，再从同一根目录完整重启，不能继续复用更新前的驻留进程。

### Terminal 5：UR5 + O6 follower 服务

初始状态：只激活 Conda，不 source ROS。

```bash
conda activate gello_ffg_linkerhand
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python experiments/launch_nodes.py \
  --robot ur_linkerhand \
  --robot-ip 192.168.12.111
```

该进程只用 `ur_rtde` 控制 UR；O6 命令和状态经 6011/6012 通信，不会打开 `can0`。

### Terminal 6：遥操主控与 LeRobot 采集

初始状态：只激活 Conda，不 source ROS。

如果还没有完成 B.5 的 `dialout` 永久配置，先给 GELLO 串口临时读写权限；每次设备重插或重启后若权限恢复，需要重新执行：

```bash
sudo chmod 666 /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0
```

更推荐长期把当前用户加入 `dialout`；`chmod 666` 只作为当前会话的临时启动步骤。

#### 首次部署时检查 GELLO offsets

这一步建议在以下情况执行：第一次部署、GELLO 机械结构拆装、Dynamixel 更换或编码器零位发生变化。参数已验证且硬件没有变化时，**不需要每次启动遥操都运行**。

先把 GELLO 六关节准确摆到已知姿态：

```text
[0, -1.57, 1.57, -1.57, -1.57, 0] rad
```

然后执行：

```bash
conda activate gello_ffg_linkerhand
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python scripts/gello_get_offset.py \
  --start-joints 0 -1.57 1.57 -1.57 -1.57 0 \
  --joint-signs 1 1 -1 1 1 1 \
  --port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0 \
  --no-gripper
```

这里仍必须加 `--no-gripper`，因为该脚本只校准 GELLO 的 1～6 号机械臂关节。正式遥操以 30 Hz 读取六轴位置，并每 100 ms 独立读取第 7 号夹爪作为 UR5 安全按钮；第 7 号掉包不会使六轴样本失效，也不会进入机械臂 offset、12 维 action 或数据集。脚本只打印计算结果，不会自动修改 `gello/agents/gello_agent.py`。

当前 `gello_agent.py` 中这个端口对应 `Left UR`，预期配置为：

```python
joint_offsets = (
    1 * np.pi / 2,
    3 * np.pi / 2,
    2 * np.pi / 2,
    2 * np.pi / 2,
    2 * np.pi / 2,
    2 * np.pi / 2,
)
joint_signs = (1, 1, -1, 1, 1, 1)
```

因此输出中的 `best offsets function of pi` 应与下面同一组相位一致：

```text
[1*np.pi/2, 3*np.pi/2, 2*np.pi/2, 2*np.pi/2, 2*np.pi/2, 2*np.pi/2]
```

若只相差整数个 `2π`，先检查 Dynamixel 多圈读数和启动时的角度解包；若不是 `2π` 等价差异，先确认 GELLO 是否真的摆在上述姿态、端口是否选对，确认无误后再决定是否更新 `PORT_CONFIG_MAP`，不要直接带着不一致参数启动 UR。

#### UR5 起始姿态的真实逻辑

遥操主控代码的 `start_joints` 默认值仍是 `None`，所以未传该参数时不会擅自移动 UR5。下面的正式命令显式传入六个值后，`--start-joints` 同时承担“UR5 启动目标”和“GELLO 多圈角度解包参考”两个用途。

启动时实际发生的是：

1. 参数解析先校验 `--start-joints` 恰好为六个有限值，并校验速度/加速度安全上限；
2. 主控只创建 follower ZMQ 客户端，发出的第一条硬件请求就是 `move_arm_to_joint_state`；
3. `URWithHandRobot` 将请求直接交给 UR5，先退出可能残留的 `servoJ` 会话，再执行阻塞式关节空间 `moveJ`；O6 灵巧手不参与也不改变目标；
4. 默认关节速度为 `0.5 rad/s`（约 `28.6 deg/s`），加速度为 `1.0 rad/s²`；到位后读取 UR5 实际关节角，最大误差必须不超过 `0.03 rad`；
5. 只有 UR5 到位后，主控才创建 wrist/base、GELLO 和 FFG 客户端，并等待 ROS 2/O6/触觉就绪；
6. 最后再比较 GELLO 当前目标和 UR5 实际位置：任一关节偏差超过 `0.5 rad` 就拒绝进入遥操，否则以每步不超过 `0.01 rad` 做必要的微调。

启动前仍应确认 UR5 到目标位姿的整个关节空间路径无人员、桌面、相机线缆和工装障碍，并把 GELLO 摆在对应的已知姿态附近。现在不再要求人工先把 UR5 摆到 home；程序会主动移动它，但这不是碰撞检测，也不能替代示教器急停和现场安全边界。

以上只描述“程序启动时”的起始对齐。进入遥操循环后，GELLO 夹爪第二次按下或 `Space` 会显式命令 UR5 回到该固定姿态；默认回位/衔接限幅为每控制周期每关节 `0.015 rad`，在默认 100 Hz 下理论目标变化上限约 `1.5 rad/s`。可用 `--arm-reset-max-step-rad` 按现场安全条件调整；增大更快，减小更慢。

第一次必须先做不采集联调：

```bash
conda activate gello_ffg_linkerhand
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python experiments/run_teleop_linkerhand.py \
  --gello-port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0 \
  --start-joints 0 -1.57 1.57 -1.57 -1.57 0
```

纯遥操会等待 FFG 目标和 O6 实际状态，但不会因为没有触觉而阻止运动。启动阶段应依次看到：

```text
[run_teleop] UR5 启动第一步：先移动到 --start-joints；此时尚未初始化相机、GELLO、FFG 或数据集。
[run_teleop] UR5 moveJ 目标: [ 0.   -1.57  1.57 -1.57 -1.57  0.  ]
[run_teleop] UR5 moveJ 中等速度: 0.500 rad/s，加速度: 1.000 rad/s²
[run_teleop] ✅ UR5 已到初始位置 (... s，最大误差 ... rad)；继续初始化其余链路。
[run_teleop] ROS 2 输入就绪。
[run_teleop] 读取两路相机与 follower 初始观测 ...
[run_teleop] 初始观测就绪，校验 12 维控制链路 ...
[run_teleop] 校验并微调 UR5 与 GELLO 起始目标 ...
[run_teleop] UR 当前关节:    [...]
[run_teleop] GELLO 目标关节: [...]
[run_teleop] 安全控制已启用：
Start 🚀🚀🚀
```

`ROS 2 输入就绪` 不是控制循环已经开始；如果下一行迟迟不出现，应检查相机或 follower。确认 UR、O6、两路相机方向都正确后停止。

确认纯遥操后，直接使用当前默认的矩阵触觉 schema 采集：

```bash
  conda activate gello_ffg_linkerhand
  cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand

  python experiments/run_teleop_linkerhand.py \
    --gello-port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0 \
    --start-joints 0 -1.57 1.57 -1.57 -1.57 0 \
    --use-save-interface \
    --repo-id local/ur5_linkerhand_matrix_touch_dataset \
    --fps 30 \
    --dashboard-fps 30 \
    --image-writer-threads 8 \
    --task-name "pick up the cube"
```

上述命令无需增加参数：`--startup-arm-speed-rad-s 0.5` 和 `--startup-arm-acceleration-rad-s2 1.0` 已是默认值。修改代码后的第一次运行前，必须先停止并重新启动 Terminal 5 的 follower，否则旧进程没有 `move_arm_to_joint_state` RPC。若希望暂时禁用自动启动回位，只能省略 `--start-joints`；此时程序会明确打印跳过提示。

无需额外可视化参数。`KBReset` 创建的唯一 Pygame 窗口同时显示：顶部 Episode/录制/GELLO 状态；中部 `WRIST` 与 `BASE` 两路 RGB；下部五个 O6 `10×4` `TACTILE MATRIX`；底部快捷键。窗口直接使用控制循环已经取得的观测，不 source ROS 2、不启动 `pressure_diagram`，也不发布任何 UR5/O6 命令。

成功启动时，Terminal 6 会出现：

```text
[run_teleop] 统一 Pygame 可视化已启动：wrist + base + Tactile matrix + Episode/录制/GELLO 状态；独立渲染进程 PID=<pid>，GUI 慢帧不会阻塞控制或 LeRobot 采样。
```

`--dashboard-fps` 默认就是 `30`，同时限制主进程发布可视化快照和子进程重绘的频率，不改变 100 Hz 控制、30 fps 采集、相机抓帧或 LeRobot schema。默认可继续使用 `30`：缩放、热力图和 `display.flip()` 已全部移到 nice `+5` 的独立进程。若整机 CPU 已被其他任务打满，仍可临时降到 `15`，但它现在只牺牲 GUI 流畅度，不应再成为采样线程的同步阻塞。窗口默认 `1600×960` 且可缩放；仍需桌面会话或 X/Wayland 转发，因为同一窗口负责接收安全快捷键。

正常退出时还会输出：

```text
[dashboard] 独立渲染进程已关闭；主循环最慢快照发布 <x.xxx> ms，丢弃可视化更新 <n> 次（不影响控制与 LeRobot 数据帧）。
```

这里的“丢弃可视化更新”表示非阻塞共享区恰好忙，仪表盘继续显示上一张最新快照；它不是 Episode 的“错过采样点”。现场仍以按 `Q` 后的 LeRobot 诊断判断数据质量。

旧启动脚本即使仍传 `--touch-visualizer` 也不会报未知参数，但只会打印“已弃用、已合并到 Pygame 仪表盘”的提示；`--touch-visualizer-setup` 同理。新命令应移除二者，避免误以为还会创建第二个 Qt 窗口。

`--image-writer-threads` 默认就是 `8`，现场命令显式写出是为了便于核对。它只改变两路临时 PNG 的写入调度，不改变数据 schema、图像内容、Episode 时间戳或最终视频，因此同一 `repo_id` 可以继续追加。`0` 表示退回同步写图，仅用于性能对照；两路 `640×480` 采集时不建议设置为 `0`。

更新后的程序在启动时还会明确打印以下两行；没有看到时，应先确认当前终端确实运行的是 `/home/xiaohei/gello_ffg_linkerhand/gello_linkerhand` 中的代码：

```text
[run_teleop] wrist/base 后台相机缓存并行读取已启用；采集主控仅传输 RGB，重复轮询不重复传输图像。
[LeRobot] ⚡ 两路图像异步写入已启用: 8 threads
```

相机后台仍会获取完整 RGB/depth frameset，以保持 RealSense 原有配置和旧诊断客户端兼容；正式采集客户端设置为 RGB-only，因此 depth 数组不会经过 ZMQ 序列化到主控，也不会进入 observation 或 LeRobot 数据集。缓存响应同时携带 color frame 的 `frame_number`、硬件时间戳和服务端序号，这些字段只用于运行时的新帧判断，不改变现有 LeRobot schema，所以可以继续使用原 `repo_id`。

仪表盘是只读显示层，不参与触觉 readiness 判定。即使面板尚在显示 `NO SIGNAL`，程序也不会把零矩阵当作真实触觉：启用触觉采集时仍必须收到 shape 为 `(5,10,4)`、source 正确且新鲜的矩阵才允许开始录制；录制中触觉中断仍会丢弃当前未完成 Episode。

启动检查会同时等待：FFG 命令、O6 实际状态、O6 `matrix_touch` 触觉。只有收到五个 `10×4`、数值合法且新鲜的矩阵后才会开始；录制中断则丢弃当前未完成 Episode。若本次任务明确不记录触觉，才按附录 B 同时给 Terminal 5/6 传 `--no-touch` 并使用独立数据集名。

采集与安全操作：

- `S`：开始一个 Episode；
- 按 `S` 后必须看到 `双相机新帧门控已启用`；wrist/base 任一帧号未更新时都只等待，不会把缓存旧图重复写入。缺少帧元数据时程序拒绝开始录制；
- `Q`：停止当前 Episode，立即输出仅针对本条轨迹的采集诊断，但暂不编码、暂不写入数据集；
- `K`：保留刚按 `Q` 停止的 Episode，执行编码并将其加入当前采集批次；writer 仍保持打开；
- `D`：删除刚按 `Q` 停止、尚未提交的 Episode，只清理当前 buffer 和临时图片，不改变任何历史 Episode；
- 等待 `K/D` 选择期间遥操继续运行，不能按 `S` 开始下一条；误按 `S` 只会提示先完成选择；
- `Esc`：录制中或等待 `K/D` 时都会自动保留当前 Episode，然后统一 `finalize()` 整批数据并退出程序；
- 正常 `Ctrl+C`：录制中断时丢弃未完成 Episode；如果已经按过 `Q`、正在等待 `K/D`，则自动保留该完整 Episode，再 `finalize()`；
- GELLO 夹爪第一次完整按下：UR5 六关节立即保持当前位置，GELLO 主臂之后的移动不再带动 UR5；
- 松开夹爪后再次按下：UR5 默认以每周期每关节最多 `0.015 rad` 回到 `[0, -1.57, 1.57, -1.57, -1.57, 0]`，再以同样的限幅平滑衔接 GELLO 当前姿态，最后恢复正常跟随；
- `Space`：在跟随、暂停、回位、恢复衔接、录制或待机状态下都优先执行安全回位，并在到位后保持暂停；要继续跟随，再按一次 GELLO 夹爪。

每次按 `Q` 后会立即输出只针对当前 Episode 的真实墙钟诊断，然后等待 `K/D`，例如：

```text
[LeRobot] 📊 Episode 采集时序诊断
  本回合状态: 待确认（K 保留 / D 删除）
  目标帧率: 30 fps (周期 33.333 ms)
  录制墙钟时长: 60.032 s
  已采集帧数: 1801
  有效墙钟帧率: 30.001 fps
  错过采样点: 0 (0.000%)
  最大调度延迟: 8.417 ms
  最大相邻帧间隔: 40.126 ms
  判断: ✅ 正常：未检测到被跳过的采样时间点。
```

```text
可以采用下面的现场判断标准：
  - 漏点率 <1%
  - 有效帧率 ≥29.5 fps
  - 最大相邻间隔 <50 ms
  满足这三项即可保留。若出现漏点率超过 2%、最大间隔重新接近 66.7 ms，或者触觉接触瞬间明显卡顿，再删除重采。
```
判断时以“错过采样点”为直接证据：`0` 表示本回合没有跨过应采而未保存的时间点；大于 `0` 会明确输出异常，表示控制循环曾一次跨过多个 33.333 ms 截止点。录制至少 1 秒、没有漏点但有效墙钟帧率仍低于目标值的 98% 时也会提示注意。诊断只增加单调时钟读取和整数/浮点计数，不修改 observation、action、触觉、图像、LeRobot `timestamp` 或视频编码帧率；程序异常中断而丢弃本回合时也会输出诊断，但会明确标记“已丢弃”。

诊断结果只描述刚刚按 `Q` 停止的这一条轨迹，不统计此前 Episode，也不会根据结果自动删除。看到结果后必须明确选择：`K` 保留，`D` 删除。为了避免对已合并的 Parquet/MP4 做危险的回滚，删除发生在 `save_episode()` 之前；因此 `D` 不会改变 Episode 编号、metadata 或历史视频。若在等待选择时直接按 `Esc`/`Ctrl+C`，程序采用防丢数据策略自动保留；确实不要该条轨迹时，应先按 `D`。

若出现 `18.878 s / 368 帧 / 19.493 fps / 错过 196 点` 一类结果，含义不是诊断误报：这一段约有 `368 + 196 = 564` 个目标采样槽，主循环只来得及保存 368 帧。第一轮排查发现旧路径每个采样帧都在主线程同步压缩两张 PNG；本机用两张随机 `640×480` 图离线测得 `add_frame()` 平均约 `47.250 ms`，已经超过 `33.333 ms` 的整帧预算。改成 8 个后台写图线程并让两路相机请求并行后，实机已从约 19.5 fps 提升到 29.47～29.65 fps。

历史版本带/不带旧 `--touch-visualizer` 的实测仍分别出现约 `1.154%` / `1.761%` 漏点，最大相邻间隔都约为 `66.9 ms`，当时已证明剩余问题不是 Qt 触觉窗口，而是请求驱动相机与录制同为 30 Hz、偶尔跨过一个相机周期。当前版本进一步改为相机后台持续采集、主控读取最新缓存、重复序号不重传图像、正式链路 RGB-only，并用双相机真实 `frame_number` 门控写入；终端计时也从每控制周期刷新降为 2 Hz。这些修改不会复制旧帧或虚报 30 fps。2026-08-09 后正式主控已不再启动该 Qt 窗口。

2026-08-10 首版统一 Pygame 窗口曾把软件缩放、触觉绘制和 `display.flip()` 同步插在 `save_interface.update()` 与下一次 `env.step()` 之间。本机离线测得默认 `1600×960` 完整重绘平均约 `5.81 ms`；现场一条 `43.207 s / 1237 帧` Episode 只有 `28.613 fps`，错过 `59` 点（`4.552%`），最大相邻间隔 `45.707 ms`。这类“很多次小延迟”会不断越过 33.333 ms 时间栅格，必须按 `D` 丢弃可重录轨迹。该同步路径现已删除，改为独立进程与非阻塞共享快照。修复后两条实机 Episode 分别达到 `29.759/29.763 fps`、漏点 `0.767%/0.786%`，最大相邻间隔 `42.686/42.732 ms`；合计漏点约 `0.777%`，确认此次性能回退已闭环。

在加入同步统一窗口之前，完整相机/写盘优化曾在相同两路相机和 30 fps 配置下实测三条 Episode：有效帧率稳定在 `29.752～29.795 fps`，单条漏点率 `0.549%～0.816%`，综合约 `0.64%`，最大相邻帧间隔 `42.417 ms`；新异步窗口的两条复测结果已经落在该现场基线范围内。诊断仍以“错过采样点: 0”为理想状态；漏点率 `<1%`、有效帧率 `≥29.5 fps` 且最大相邻间隔 `<50 ms` 时可正常保留。只有完整链路长期超过 `2%`、重新出现约 `66.7 ms` 间隔或持续达不到 29.5 fps，才继续排查负载或考虑降低 `--fps`；降低 fps 会改变数据集 schema，必须换新的 `repo_id`。

`Q` 只管数据，不会自动暂停 UR5，等待 `K/D` 时遥操仍继续。若选择 `D` 可直接删除；若选择 `K`，建议先按一次 GELLO 夹爪并确认 UR5 已暂停，再按 `K` 编码保存，因为视频编码可能让主控制循环停顿数秒。保存完成后再调整桌面。恢复前建议先把 GELLO 主臂摆到安全姿态附近，再按第二次夹爪。软件暂停/回位不能替代 UR 示教器急停和现场安全边界。

`S/Q/K/D/Esc/Space` 全部由统一 Pygame 仪表盘接收，使用前只需确认这一个窗口具有键盘焦点，不再需要在触觉窗和键盘窗之间切换。顶部状态块会实时确认 Episode 与 GELLO/UR5 状态，底部会高亮当前有效操作；GELLO 夹爪按钮仍不依赖窗口焦点。不能把 `Space` 当作硬件急停。

Pygame 2.6.1 导入时产生的 `pkg_resources is deprecated` 是第三方弃用提示，与 UR5/GELLO 通信无关；仪表盘模块已只针对这一条 warning 做局部屏蔽，不会隐藏实际控制异常。

#### 中断后的同名数据集追加

- 已有至少一个完整 Episode：启动时本地加载并校验 fps、dtype、shape 和 names，然后从下一个 Episode 继续写；
- 同一 `repo_id` 同时只允许一个采集进程持有写锁；若提示“正被另一个采集进程使用”，先关闭重复启动的主控，不要绕过锁；
- 每次 `Q`：停止采样并等待确认，不调用 `save_episode()`；按 `K` 后才保持 writer 打开并写入当前 Parquet/MP4，按 `D` 则删除当前未提交 buffer；
- `Esc` 或正常 `Ctrl+C`：统一 `finalize()` 当前批次。正在录制时按 `Ctrl+C` 会丢弃未完成 Episode；已经按 `Q` 等待确认时退出则自动保留，确需删除必须先按 `D`；
- 下一次以同一 `repo_id` 启动：继续使用原数据集文件夹和 metadata，从下一个 Episode 序号追加。LeRobot v3 会为这个新批次使用目录内的下一个物理 Parquet/MP4，这是防止覆盖旧批次，并不是创建新数据集；
- 第一次启动尚未保存任何 Episode 就中断：下次仅在 metadata 同时明确为 `total_episodes=0`、`total_frames=0` 时，清理未完成缓存并在原 `repo_id` 的同一路径恢复；不会改名，也不会创建 `<dataset>.incomplete-*`；
- 按 `K` 后当前批次仍未 `finalize()`；不要在“编码视频中”或待机阶段强制断电、关终端或 `kill -9`。结束本批时应使用 `Esc` 或正常 `Ctrl+C`，并等终端出现“当前采集批次已 finalize”。

### C.2 推荐启动顺序

```text
Terminal 1 bridge
    → Terminal 2 O6 驱动
    → Terminal 3 FFG
    → Terminal 4 相机
    → Terminal 5 follower
    → Terminal 6 先纯遥操，后采集
```

bridge 先启动可保证 O6 状态和命令链路完整；O6 驱动创建 matrix publisher 时已经有 subscriber，会开始读取并发布完整矩阵。

Terminal 5 必须使用本次更新后的代码重新启动。Terminal 6 一运行就会先移动 UR5；启动前确认关节空间路径安全并把手放在示教器急停附近。UR5 到位后，才会继续连接相机、GELLO、FFG 和数据集并检查 O6 状态。

### C.3 可选诊断终端

初始状态：退出 Conda，只激活 ROS 2；同时 source 手工作区以便节点/类型可见。

```bash
conda deactivate
ros2_env
source /home/xiaohei/gello_ffg_linkerhand/ros2_hand_ws/install/setup.bash
source /home/xiaohei/gello_ffg_linkerhand/ros2_ffg_ws/install/setup.bash
```

逐项检查控制链路：

```bash
ros2 topic hz /cb_right_hand_control_cmd
ros2 topic hz /cb_right_hand_state
ros2 topic info /gello/right_hand_control_cmd -v
```

检查当前矩阵触觉链路：

```bash
ros2 topic info /cb_right_hand_matrix_touch -v
ros2 topic hz /cb_right_hand_matrix_touch
ros2 topic hz /cb_right_hand_matrix_touch_mass
ros2 topic echo /cb_right_hand_matrix_touch --once
```

期望关系：

- `/cb_right_hand_control_cmd`：FFG 有 publisher，bridge 有 subscriber；
- `/gello/right_hand_control_cmd`：bridge 有 publisher，O6 驱动有 remap 后的 subscriber；
- `/cb_right_hand_state`：O6 驱动有 publisher，bridge 有 subscriber；
- `/cb_right_hand_matrix_touch`：O6 驱动有 publisher，新版 bridge 有 subscriber；JSON 中五个键都必须是 `10×4`；
- `/cb_right_hand_force`：0 publisher 且新版 bridge 不订阅，属于预期状态。

### C.4 数据集检查

矩阵触觉方案的默认目录：

```text
~/.cache/huggingface/lerobot/local/ur5_linkerhand_matrix_touch_dataset/
```

检查 metadata：

```bash
conda activate gello_ffg_linkerhand
python -c "from lerobot.datasets.lerobot_dataset import LeRobotDataset; d=LeRobotDataset('local/ur5_linkerhand_matrix_touch_dataset'); print(d.fps); print(d.meta.features)"
```

必须确认：

- `observation.state.shape == (12,)`；
- `action.shape == (12,)`；
- `observation.touch.shape == (5,10,4)`；
- `observation.touch.names == ["finger", "row", "column"]`，finger 语义顺序与 0.5 节一致；
- 两路图像均为 `(480,640,3)`；
- fps 为 30。

当前 `--no-touch` 数据集则应确认 `observation.touch` **不存在**，其余 state/action、两路图像和 fps 保持上述定义；必须使用 `local/ur5_linkerhand_no_touch_dataset` 等不同的 `repo_id`。

### C.5 正确停止顺序

1. Terminal 6 按 `Esc`，等待 Episode 视频编码完成；
2. Terminal 5 `Ctrl+C`，停止 UR follower；
3. Terminal 4 `Ctrl+C`，停止相机；
4. Terminal 3 `Ctrl+C`，停止 FFG；
5. 让 O6 回到安全姿态后，Terminal 2 `Ctrl+C`；
6. Terminal 1 `Ctrl+C`，停止 bridge。

---

## 附录 A：矩阵触觉实现细节（已完成）

### A.1 实机 shape 的依据

当前 O6 的 CAN 类把每指矩阵初始化为 `(10,4)`；历史 ROS 可视化日志在真实数据到达后持续报告 `thumb_matrix: 10×4`。因此融合协议固定为：

```python
TOUCH_SHAPE = (5, 10, 4)
TOUCH_DIM = 200
```

ROS 驱动刚启动时通用占位字典可能短暂为 `12×6` 且值为 `-1`。bridge 会拒绝这种混合/占位帧，直到五个键都变成合法 `10×4`：

```text
thumb_matrix, index_matrix, middle_matrix, ring_matrix, little_matrix
```

### A.2 为什么不在 Conda 直接调用 SDK

`ros2_hand_ws` 仍是 `can0` 的唯一所有者。手驱动为了分摊 CAN 阻塞，在不同周期调用五个逐指 getter，再把它们组合成 `/cb_right_hand_matrix_touch`；这些值与 `get_matrix_touch()` 返回的五矩阵一致。融合层订阅该 ROS topic，不在 Conda 再创建 `LinkerHandApi`，也没有修改官方 ROS 驱动源码。

### A.3 bridge 与协议 v3

`ros2_bridge/ros2_hand_bridge.py` 订阅 `std_msgs/msg/String`，解析 JSON 后按下列顺序展平：

```text
finger-major → row-major → column-major
thumb → index → middle → ring → little
```

ZMQ telemetry 同时携带：

```text
touch:        200 个数值
touch_shape:  [5, 10, 4]
touch_source: matrix_touch_raw
```

`gello/robots/linker_hand.py` 只有在协议版本为 3、shape 完全匹配、数值均在 0～255 且 source time 比上一帧更新时，才恢复 `(5,10,4)` 并置 `hand_touch_ready=true`。任何旧 20 维消息都会被协议版本或 shape 校验拒绝。

### A.4 LeRobot schema

当前 feature 为：

```python
features["observation.touch"] = {
    "dtype": "float32",
    "shape": (5, 10, 4),
    "names": ["finger", "row", "column"],
}
```

默认 `repo_id` 是 `local/ur5_linkerhand_matrix_touch_dataset`。旧 20 维 force、旧 6 维摘要和无触觉数据都不能追加到该目录。每帧写入前还会再次检查三维 shape、有限值和 0～255 范围。

### A.5 性能与完整性

- 每帧是 200 个原始值，ZMQ 传输量远小于两路 RGB；
- 现场矩阵合值 topic 曾实测约 58 Hz，正式采集时还应同时观察完整矩阵 topic 与 `/cb_right_hand_state` 的频率；
- LeRobot 默认 30 fps、图像异步写入线程默认 8；相机后台持续抓帧，正式主控只传 RGB，且只有 wrist/base 真实帧号都前进才保存；先用按 `Q` 输出的诊断验证，若硬件本身仍持续无法达到 30 Hz，才降低 `--fps` 并换新 `repo_id`；
- 不使用 `/cb_right_hand_matrix_touch_mass` 代替完整矩阵；
- 传感器结构本身产生的固定补零可以原样保存，通信缺帧、`-1`、错 shape 不能用人工补零掩盖。

---

## 附录 B：可选方案——完全不记录触觉

这个可选方案不需要再改代码，但 follower 和采集主控都建议显式关闭触觉。

Terminal 5：

```bash
python experiments/launch_nodes.py \
  --robot ur_linkerhand \
  --robot-ip 192.168.12.111 \
  --no-touch
```

Terminal 6：

```bash
python experiments/run_teleop_linkerhand.py \
  --gello-port /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0 \
  --start-joints 0 -1.57 1.57 -1.57 -1.57 0 \
  --use-save-interface \
  --no-touch \
  --repo-id local/ur5_linkerhand_no_touch_dataset \
  --fps 30 \
  --task-name "pick up the cube"
```

效果：

- LeRobot features 中完全没有 `observation.touch`；
- 启动和录制不等待 `matrix_touch`；
- state/action 仍为 12 维，两路 RGB 仍正常记录；
- 不能向含旧 force 或当前矩阵触觉的已有数据集追加。

bridge 仍必须运行，因为它还负责 FFG、O6 命令和 O6 实际状态；“不记录触觉”不等于可以关闭 bridge。当前 bridge 仍订阅 matrix topic，所以 `--no-touch` 只改变 readiness 和数据集 schema，不会关闭 ROS 侧矩阵读取。

---

## 附录 C：常见问题排查

### bridge 启动时报 `Context has no such option: HANDLE`

错误发生在 `self.create_timer()`，但根因不是 timer，也不是 `pyzmq` 版本：旧 bridge 在继承 `rclpy.node.Node` 后又执行了 `self._context = zmq.Context()`，覆盖了 rclpy 的内部 Context。rclpy 随后访问 `self._context.handle` 时，ZMQ 把 `handle` 当成一个不存在的 ZMQ option，于是抛出：

```text
AttributeError: Context has no such option: HANDLE
```

当前 `ros2_bridge/ros2_hand_bridge.py` 已统一改用 `self._zmq_context` 创建和关闭 ZMQ socket，保留 `Node._context` 给 rclpy。若仍看到完全相同的堆栈，先确认终端运行的是本目录更新后的文件，而不是另一份旧副本：

```bash
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
rg -n '_context|_zmq_context' ros2_bridge/ros2_hand_bridge.py
python3 ros2_bridge/ros2_hand_bridge.py
```

### 相机报 `Address already in use`（5000/5001）

原因是已有进程仍在监听该端口，通常是上一次 launcher 的相机子进程没有随父进程退出。它与 RealSense 序列号是否正确无关；同一个 TCP 地址只能由一个服务 bind。

先只读确认占用者：

```bash
ss -ltnp | grep -E ':(5000|5001)\b'
lsof -nP -iTCP:5000 -sTCP:LISTEN
lsof -nP -iTCP:5001 -sTCP:LISTEN
ps -ef | grep '[l]aunch_camera_nodes.py'
```

确认 PID 确实属于旧相机服务后，先发送正常终止信号；仅在它拒绝退出时再使用 `-KILL`：

```bash
kill <旧相机PID>
# 等待并重新检查；仍不退出时才执行：
kill -KILL <旧相机PID>
```

确认两个端口都空闲后，只启动一份 `experiments/launch_camera_nodes.py`。新版父进程会监视两个子进程，并在 `Ctrl+C` 后 terminate/join，正常退出不应再留下端口占用。

### 相机超时：区分“服务空闲”和“RealSense 不出帧”

旧版的 `Timeout in Camera Server` 通常只是 REP socket 一秒内没有客户端请求，单独出现时不代表相机坏了。当前服务已把这种空闲轮询静默处理；真正需要处理的是以下两类新错误：

- launcher 在 `Camera warmup passed` 之前报 `Frame didn't arrive within 5000`：相机已经枚举，但 RealSense pipeline 没收到帧；
- 主控报 `相机服务请求超时 (tcp://127.0.0.1:5000/5001)`：对应子进程未运行、卡在取帧或已经退出。

先停止所有相机服务，再检查枚举和 USB 链路：

```bash
rs-enumerate-devices -s
lsusb -t
```

本轮两台相机均以 5 Gbps 枚举，但直接 `wait_for_frames()` 都超时，排除了“只是 TCP 没客户端”，也没有证据指向 USB 只协商到 480 Mbps。对 D415 `204222068556` 和 D435 `239122070951` 执行 RealSense 硬件复位后，两台直接取帧分别约 0.67 秒和 0.76 秒恢复，RGB/depth shape 均为 `(480,640,3)` / `(480,640,1)`。

只有在枚举正常但预热仍报收不到帧时，才执行下面的设备复位；运行前必须先停止所有使用这两台相机的进程：

```bash
conda activate gello_ffg_linkerhand
python - <<'PY'
import pyrealsense2 as rs

targets = {"204222068556", "239122070951"}
for device in rs.context().query_devices():
    serial = device.get_info(rs.camera_info.serial_number)
    if serial in targets:
        print(f"hardware reset: {serial}")
        device.hardware_reset()
PY
sleep 5
python experiments/launch_camera_nodes.py
```

若仍失败，再检查 USB 线、端口、供电和是否有其他 RealSense 消费者；不要让主控无限等待第一次观测。

### 打印 `ROS 2 输入就绪` 后没有立即运动

这行只证明两项条件满足：bridge 已收到 FFG 命令、follower 已收到 O6 实际状态。它不代表相机、UR follower、GELLO 串口和起始对齐都已经通过。后续阶段为：

```text
UR5 moveJ 到 --start-joints
  → ROS 2 输入就绪
  → 读取两路相机与 follower 初始观测
  → 校验 12 维 action/state
  → 打印 UR 当前关节和 GELLO 目标关节
  → 安全插值对齐
  → Start
```

- 停在“UR5 启动第一步”：检查 Terminal 5 是否已用新代码重启、UR 示教器是否处于可远程控制状态，以及是否发生 protective stop；程序不会继续初始化其他链路；
- 停在“读取两路相机与 follower 初始观测”：检查 Terminal 4 的两个预热日志、5000/5001，以及 Terminal 5 是否存活；
- 停在“校验并微调 UR5 与 GELLO 起始目标”：观察打印的两组关节值；超过 `0.5 rad` 会安全拒绝，不能提高阈值硬闯；
- 已出现 `Start` 后才停止，并伴随 `-3001` 或 `SerialException`：检查 GELLO USB，而不是先重启 UR。

### GELLO 初始化报 `-3001`

`-3001` 是 Dynamixel SDK 的 `COMM_RX_TIMEOUT`：串口本身可能打开成功，但在规定时间内没有收到舵机应答。若 ID 1～6 全部超时，优先检查共同链路：GELLO 主机械臂是否上电、总线电源、FTDI/TTL 线、波特率和端口，而不是同时假设六个舵机都坏了。

若新版日志明确写着 `[DynamixelDriver] 可选输入舵机 ID 7 读取失败`，说明异常仅来自夹爪按钮通道：程序会保留上次按钮状态，1～6 号关节及 UR5 跟随继续运行；修好 ID 7 的接线/供电后会自动提示通信恢复。若出现 `warning, Dynamixel required IDs (1, 2, 3, 4, 5, 6) comm failed (n/5)`，则失败来自六轴强制组；连续 5 次后会按设计安全停止，需要检查共同总线。

本轮第一次 `gello_get_offset.py` 报错的已确认原因就是 **GELLO 主机械臂没有开机**。上电后再运行即可。旧驱动会在 torque 设置失败后仍打印 `Successfully initialized`，因此“成功”与后续 warning 同时出现并不可信；当前驱动必须成功设置 torque 状态并在 2 秒内读到首帧真实关节值，才会报告初始化成功。

还应确认权限和占用：

```bash
ls -l /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0
lsof /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0
groups xiaohei
```

### 如何解读运行中的 `-3001/-3002` warning

结论是：目前功能正常，但 Dynamixel 通信存在少量瞬时丢包，不建议直接把 warning 隐藏。错误码定义可在本机 Dynamixel SDK 的 `/home/xiaohei/miniconda3/envs/gello_ffg_linkerhand/lib/python3.11/site-packages/dynamixel_sdk/robotis_def.py:48` 附近核对：

- `-3001 / COMM_RX_TIMEOUT`：没有在超时时间内收到完整状态包；
- `-3002 / COMM_RX_CORRUPT`：收到的状态包不正确，可能不完整或校验失败。

对当前 30 Hz 六轴读取和 10 Hz 可选夹爪读取的具体影响如下：

- 六轴出现一次 `(1/5)`：本次 30 Hz 采样失败，UR5 暂时保持上一目标约 `33 ms`；
- 出现 `(2/5)`：表示连续丢了两次，约 `67 ms`；
- 随后又回到 `(1/5)`：表示中间已经读成功，连续失败计数清零后又发生了一次新丢包；
- ID 7 失败：该时间段夹爪安全按钮保持上次状态；“通信已恢复”表示下一次读取成功。若按下和松开都发生在掉包期间，这次按钮事件可能被漏掉；
- 达到 `(5/5)`：程序会认为 GELLO 主六轴通信不可靠并安全停止。

按该次实机日志顺序，warning 主要集中在 `Start` 之前；从 `Time passed: 0.56` 到 `380.75` 没再看到六轴 warning，因此该运行阶段总体稳定，数据集原目录恢复也正常。对应的内核日志检查窗口内还有以下证据：

- GELLO FTDI 稳定连接为 `ttyUSB1`，并已直连 USB 根端口；
- `10:08` 连接后没有新的 GELLO FTDI `error -71` 或 `USB disconnect`；
- 另一个 CH341 设备仍发生过重连，但它不是 GELLO 的 FTDI。

因此，这一批日志更像 Dynamixel TTL 总线启动阶段的偶发丢包，而不是 GELLO FTDI 再次从操作系统消失。建议按以下标准判断：

- 只在启动时偶发几次、运行中不卡顿：可以继续使用，但正式采集前先空跑 `10 min`；
- 运行中每秒反复出现、开始出现 `(2/5)` 以上或机械臂肉眼卡顿：停止采集，检查 GELLO 供电、ID 7 接头、1～7 号菊花链线缆和公共地；
- 出现 `(5/5)`、`SerialException`、`error -71` 或 `USB disconnect`：立即停止，按严重通信故障处理。

这些软件按钮不能替代 UR 硬件急停；尤其夹爪通道掉包期间，应优先使用示教器急停保证安全。

### 遥操运行中报 `SerialException: device ... returned no data`

这条异常来自 GELLO leader 的 FTDI 串口，不是 UR5 的网络连接。本轮内核日志在故障时刻明确记录：

```text
usb_serial_generic_write_bulk_callback - nonzero urb status: -71
USB disconnect
FTDI USB Serial Device converter now attached ...
```

同日内核日志还在 `17:32:17` 明确记录当时旧设备序列号 `FTBTJFYI` 的 FTDI 从 `ttyUSB1` 断开，重新寻址时出现 `device not accepting address ..., error -71`；`17:53:04～17:53:55` 又出现 CH341、PCAN、FTDI 和其他 USB 设备成批断开，随后 `/dev/serial/by-id/` 与 `/dev/ttyUSB*` 均消失。这不是单个 Python warning，而是 USB 链路或共享 Hub/供电层面的故障。`by-id` 路径重建后能指向新节点，但原串口文件描述符已经失效，运行中的进程不能安全续接，所以必须先稳定硬件，再重新启动遥操。

复现时立即保留证据：

```bash
journalctl -k --since '10 minutes ago' | grep -E 'FTDI|ttyUSB|disconnect|urb status|-71'
readlink -f /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0
lsof /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAOEW7T-if00-port0
```

本机 FTDI 位于 Bus 1 的 Genesys 480 Mbps Hub 后面，并与 FFG 的 CH340、PCAN 等设备共享 Hub；两台 RealSense 则在另一条 5 Gbps 总线上。现场 `power/control=on`，没有证据表明是 USB autosuspend；故障期间也没有第二个进程持有 FTDI。因此当前优先级应是：

1. 更换短且屏蔽良好的 USB 数据线，固定接头并做好应力释放；
2. 尽量把 GELLO FTDI 直连主板 USB，或使用可靠的独立供电 Hub，不与多台串口/CAN 适配器共用不稳定 Hub；
3. 检查 GELLO 舵机电源、USB 地与设备接地，减少电机动作造成的电源跌落和电磁干扰；
4. 完成 `dialout` 永久权限配置，因为重枚举后的新 `ttyUSB*` 会恢复 `root:dialout 0660`；
5. 若内核没有断链记录，再用 `lsof` 排查多进程争用，并检查 ModemManager，而不是一开始就禁用系统服务。

代码侧现在会在连续 5 次通信失败或任意串口异常后，把后台读取错误传回主线程，打印安全停止信息并关闭 leader、follower 的 ZMQ 客户端和相机客户端，避免主控继续发送陈旧 GELLO 目标；Terminal 5 的 follower 服务仍需按 C.5 单独停止。但软件 fail-fast 不能修复物理 USB 链路，线缆、供电和接地仍需处理。

### 如何确认“UR 不动”是不是 UR5 断连

先看 GELLO 异常来自哪个文件：若堆栈在 `serialposix.py`、`DynamixelSDK` 或 `gello/dynamixel/driver.py`，它描述的是 leader 串口。再对 UR 做只读检查：

```bash
printf 'robotmode\nsafetymode\nrunning\nquit\n' | nc -w 2 192.168.12.111 29999
ss -tnp | grep -E '192\.168\.12\.111|:6001'
```

本次进入控制前打印的 UR 与 GELLO 分别约为 `[0,-1.571,1.571,-1.571,-1.571,0]` 和 `[0.041,-1.601,1.591,-1.614,-1.583,0.011]`，最大偏差仅约 `0.043 rad`，所以起始检查正确通过并进入 `Start`；数秒后才出现串口 warning，也进一步说明故障不在起始对齐。

故障后实测 UR Dashboard 仍返回 `RUNNING`、`NORMAL`、program running，follower 的 6001 请求和 UR 状态读取也正常。此时 UR 已移动到约 `[-0.055,-1.643,1.477,-1.621,-1.387,-0.052]`，因此 UR 不再动是 leader 数据源断了，而不是 UR RTDE 断开。重新启动前应读取 **当时的 UR 当前关节**，把 GELLO 摆到接近它的位置，再通过 `0.5 rad` 检查；不要假设 UR 仍在最初的 `[0,-1.57,1.57,-1.57,-1.57,0]`。

### bridge 仍警告 `O6 get_force publisher`

新版 bridge 已经没有 force subscription；诊断项应显示 `O6 matrix_touch publisher`。如果仍看到：

```text
[WARN] ... O6 get_force publisher
```

说明运行的是旧 v2 进程或另一份旧脚本。停止 Terminal 1、5、6，确认源码后一起重启：

```bash
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
rg -n 'PROTOCOL_VERSION|matrix_touch_topic|_matrix_touch_sub' \
  gello/hand_io.py ros2_bridge/ros2_hand_bridge.py
```

应看到协议版本 3 和 `/cb_right_hand_matrix_touch`，不应再尝试把矩阵 topic remap 成 force topic。

### 采集启动提示“未收到 O6 matrix_touch 触觉”

原因优先级：

1. O6 启动时漏了 `-p is_touch:=true`；
2. O6 驱动、bridge 或 Terminal 5 未按新协议重启；
3. bridge 的 `--matrix-touch-topic` 被改成了错误名字；
4. 驱动刚启动，五指仍混有 `12×6/-1` 占位值，尚未全部更新为 `10×4`；
5. 实际消息缺少某个 finger key、shape 改变、数值越界或 CAN 通信中断。

检查：

```bash
ros2 topic list | rg 'cb_right_hand'
ros2 topic info /cb_right_hand_matrix_touch -v
ros2 topic hz /cb_right_hand_matrix_touch
ros2 topic echo /cb_right_hand_matrix_touch --once
ros2 topic echo /cb_right_hand_info --once
```

正常 JSON 必须同时有 `thumb_matrix`、`index_matrix`、`middle_matrix`、`ring_matrix`、`little_matrix`，每个都是 10 行 × 4 列且值在 0～255。bridge 若拒绝消息，会直接打印缺键、行数、列数或非法数值原因。

### bridge 报 matrix shape 不是 `(5,10,4)`

通用 SDK 的初始占位矩阵可能是 `12×6`，启动早期短暂拒绝属于预期；五指更新完成后应稳定为 `10×4`。若持续收到其他 shape，不要截断、补齐或强制 reshape：先核对实机型号、SN/touch_type 和 ROS 原始消息。只有确认硬件布局真的改变后，才能同步更新 `TOUCH_SHAPE`、协议测试和 LeRobot schema，并使用全新 `repo_id`。

### 旧 20/24 维 force 消息还能否使用

不能接入当前协议。v3 已移除 force subscription 和 `normalize_force_touch()`；旧 20/24 维数据集可保留读取，但不能追加当前矩阵帧。若某个进程发送协议 v2 或 20 维 touch，新 Wrapper 会明确拒绝，而不是猜测转换关系。

### bridge 报 `O6 remapped command subscriber` 未连接

原因：O6 驱动未启动，或启动命令缺少 remap。

确认 Terminal 2 含：

```text
-r /cb_right_hand_control_cmd:=/gello/right_hand_control_cmd
```

### `ModuleNotFoundError: No module named 'zmq'`

原因：`pyzmq` 只装在 Conda，ROS 2 系统 Python看不到。

```bash
sudo apt install -y python3-zmq
```

### 主控提示未收到 O6 实际状态

检查 CAN、O6 电源、驱动和 topic：

```bash
ip -details link show can0
ros2 topic hz /cb_right_hand_state
```

不要同时启动其他 Python 或 ROS 手驱动占用同一 CAN 接口。

### 主控提示未收到 FFG 命令

```bash
ros2 topic hz /cb_right_hand_control_cmd
ls -l /dev/serial/by-id/
groups "$USER" | grep dialout
```

确认 FFG 配置中的 `motion_type: linkerforce`、`robotname_r: o6`，并重新做标定。

### LeRobot 拒绝追加 shape/names/fps 不一致

这是预期保护。换一个新的 `--repo-id`，不要手工修改 metadata。旧 6 维摘要、旧 20/24 维 `get_force` 和无触觉数据集，都不能追加当前 `(5,10,4)` 矩阵触觉帧。

### 中断后同一 `repo_id` 仍无法加载

先看它属于哪一类：

- 终端提示 `0 Episode / 0 Frame`：新版会清理未完成缓存并在原目录、原 ID 原地恢复，不会再创建 `.incomplete-*`，不需要手工删除原目录；
- 已有完整 Episode，且上批由新版通过 `Esc` 或正常 `Ctrl+C` 结束并打印“当前采集批次已 finalize”：应能直接在原目录追加；
- 使用 2026-08-19 之前的版本按过 `D`，且出现 MP4 帧数大于 `meta/info.json.total_frames`：旧版可能残留 `dtype=video` 临时 PNG。先完整备份，再按每条 Episode 的 `length` 与视频时间区间定位多余尾帧；不要只按 MP4 文件编号判断损坏，也不要直接删除整条历史 Episode；
- 旧版本留下的 Parquet footer 损坏，或在新版按 `K` 保存后、尚未结束批次时被断电/`kill -9`：不要直接删除原目录。先完整备份数据集，再单独检查 `meta/info.json`、`meta/episodes`、`data` Parquet 和两路 MP4 的一致性；这类已落盘损坏不能靠猜测自动修复。

### GELLO 自动选错串口

GELLO 和 FFG 都可能出现在串口列表中。正式运行必须使用稳定的 `/dev/serial/by-id/...` 并显式传 `--gello-port`，不要依赖扫描到的第一个设备。

---

## 附录 D：离线验收

Conda 测试：

```bash
conda activate gello_ffg_linkerhand
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
python -m unittest discover -s tests -v
python -m compileall -q gello experiments ros2_bridge
```

2026-08-19 当前结果：Conda 下 `unittest discover` 共 61 项，60 项通过、1 项因 Conda 无 `rclpy` 按设计跳过；`compileall` 通过。测试覆盖 GELLO 六轴位置专用读取与断链、协议 v3、五指矩阵、ZMQ Wrapper、相机后台持续采集、v2 帧元数据、RGB-only、重复轮询轻量响应、旧相机协议兼容与错目录诊断、双相机并行读取和新帧门控、2 Hz 终端刷新、LeRobot schema、8 线程异步图像写入与安全关闭、同批合并与原目录续采、K/D 及两路 `video_keys` 临时 PNG 删除、真实墙钟漏点诊断、UR5 安全状态机，以及 dummy SDL 下统一仪表盘的双相机/触觉/状态完整渲染、颜色映射、窗口缩放、独立渲染进程、共享快照、按键队列和非阻塞锁冲突行为。旧 `TouchVisualizerProcess` 兼容 helper 仍有隔离测试，但正式主控不再调用它。

若只回归本轮新增功能：

```bash
python -m unittest discover -s tests -p 'test_dynamixel_disconnect.py' -v
python -m unittest discover -s tests -p 'test_arm_safety.py' -v
python -m unittest discover -s tests -p 'test_lerobot_append.py' -v
python -m unittest discover -s tests -p 'test_lerobot_recording_diagnostics.py' -v
python -m unittest discover -s tests -p 'test_camera_background_protocol.py' -v
python -m unittest discover -s tests -p 'test_robot_env_parallel_cameras.py' -v
python -m unittest discover -s tests -p 'test_teleop_dashboard.py' -v
python -m unittest discover -s tests -p 'test_touch_visualizer.py' -v
```

ROS 2 系统 Python 下另有一项端到端桥接测试：它从 `std_msgs/msg/String` 发布完整矩阵 JSON，经 `ROS2HandBridge` 和 ZMQ 到 `LinkerHandRobot`，校验最终数值和 shape 与原始矩阵完全一致：

```bash
conda deactivate
ros2_env
cd /home/xiaohei/gello_ffg_linkerhand/gello_linkerhand
/usr/bin/python3 -m unittest discover -s tests \
  -p 'test_ros2_hand_bridge_matrix.py' -v
```

2026-07-20 当前结果：1 项通过。

若只回归本轮新增的断链行为：

```bash
python -m unittest discover -s tests -p 'test_dynamixel_disconnect.py' -v
```

本轮实机/集成验证结果：

- bridge 已能越过 `create_timer()` 启动，不再出现 ZMQ/rclpy Context 冲突；
- 矩阵触觉 ROS String → bridge → ZMQ → Conda Wrapper 的自动化端到端测试已通过，指序与 `(5,10,4)` shape 保持不变；
- 两台 RealSense 硬件复位后均能直接取帧；双相机 ZMQ 同时读取约为 0.014 秒和 0.022 秒；
- 相机 launcher 在 `Ctrl+C` 后未留下子进程，也未继续占用 5000/5001；
- UR Dashboard 为 `RUNNING` / `NORMAL`，follower 状态读取正常；
- 起始对齐保护的模拟检查验证：`0.6 rad` 会拒绝，`0.025 rad` 会拆成 3 步；
- GELLO 的 pyserial 异常与连续 5 次 `-3001` 都能传递到主控制线程。

代码与离线桥接层已完成，仍需完成的实机验收有三项：第一，更换/重布 GELLO USB 线与供电后做持续遥操，确认内核不再出现 `-71` 断链；第二，用真实 O6 验证五指矩阵持续更新，并向 `local/ur5_linkerhand_matrix_touch_dataset` 连续追加两条 30 fps Episode 后重启回读；第三，在清空工作区并准备急停的条件下，实测 GELLO 夹爪首按暂停、再按回位/恢复及 `Space` 回位保持，确认实际 UR 速度、方向和 home 姿态符合现场要求。这些步骤涉及真实硬件运动，本次没有为了离线测试而自动驱动 UR5/O6。

ROS 2 工作区可重新编译确认：

```bash
conda deactivate
ros2_env
cd /home/xiaohei/gello_ffg_linkerhand/ros2_hand_ws
colcon build --symlink-install
```

```bash
conda deactivate
ros2_env
cd /home/xiaohei/gello_ffg_linkerhand/ros2_ffg_ws
colcon build --symlink-install
```

离线测试不能替代真实硬件验证。首次上机必须先运行“不采集联调”，保持 UR 急停可用、降低速度，并清空机械臂和灵巧手工作区。

---

## 附录 E：本次实采数据格式与真实帧示例

本节对应 2026-08-06 代码验证采集的数据集：

```text
/home/xiaohei/.cache/huggingface/lerobot/local/ur5_linkerhand_matrix_touch_dataset
```

以下内容来自对 `info.json`、全部 Parquet 和两路 MP4 的只读回读。该数据集仅用于验证采集代码与数据链路，不作为训练集。验收确认其采用正确的 LeRobot v3.0 格式，`robot_type=ur5_linkerhand_o6`，包含 5 个 Episode、7452 帧、1 个任务，采样率为 30 fps。当前任务文本为 `pick up the cube`。

本次格式与完整性检查结果：

- 7452 行数据与 `info.json`、Episode metadata 完全一致，全局 `index=0..7451` 连续；
- 每个 Episode 的 `frame_index` 均从 0 连续递增，`timestamp=frame_index/30`；
- state/action/touch 的 dtype、shape 和 names 均与采集代码 schema 一致；
- 所有数值均为有限值，O6 state/action 与触觉值均在 0～255 范围内；
- base/wrist 两个 MP4 均为 AV1、640×480、30 fps、7452 帧，可全量无错误解码，视频帧数与 Parquet 行数一致；
- 使用 LeRobot `pyav` 后端可跨全部 Episode 边界正常回读 state、action、touch、base/wrist 图像和 task。

### E.1 磁盘目录结构

```text
ur5_linkerhand_matrix_touch_dataset/
├── data/
│   └── chunk-000/file-000.parquet
├── meta/
│   ├── episodes/chunk-000/file-000.parquet
│   ├── info.json
│   ├── stats.json
│   └── tasks.parquet
└── videos/
    ├── observation.images.base/chunk-000/file-000.mp4
    └── observation.images.wrist/chunk-000/file-000.mp4
```

- `data/...parquet` 保存 state、action、touch 和各类索引，共 7452 行、5 个 row group；
- `videos/...mp4` 分别保存 base 与 wrist 相机画面，两路视频各有 7452 帧；
- `meta/episodes/...parquet` 保存 Episode 长度、数据行范围、视频时间范围和分 Episode 统计；
- `meta/tasks.parquet` 将 `task_index=0` 映射为 `pick up the cube`；
- `meta/info.json` 声明完整 feature schema，`meta/stats.json` 保存全数据集统计量。

5 个 Episode 的边界为：

| Episode | 数据集全局索引 | Episode 内帧号 | 帧数 | 时长 | data/video file | MP4 时间范围 |
|---:|---|---|---:|---:|---|---|
| 0 | `0..1149` | `0..1149` | 1150 | 38.333 s | `file-000` | `[0.000, 38.333)` |
| 1 | `1150..2857` | `0..1707` | 1708 | 56.933 s | `file-000` | `[38.333, 95.267)` |
| 2 | `2858..4296` | `0..1438` | 1439 | 47.967 s | `file-000` | `[95.267, 143.233)` |
| 3 | `4297..6215` | `0..1918` | 1919 | 63.967 s | `file-000` | `[143.233, 207.200)` |
| 4 | `6216..7451` | `0..1235` | 1236 | 41.200 s | `file-000` | `[207.200, 248.400)` |

`file-000` 同时容纳 5 个 Episode，并通过连续的数据索引和视频时间区间区分；这是 LeRobot 正常的文件打包方式，不要求一个 Episode 独占一个文件。

### E.2 单帧逻辑数据格式

| 字段 | Parquet / 媒体格式 | LeRobot 读取结果 | 顺序与含义 |
|---|---|---|---|
| `observation.state` | `fixed_size_list<float>[12]` | `torch.float32 (12,)` | UR5 实际关节 6 维（rad）+ O6 实际电机值 6 维（0～255） |
| `action` | `fixed_size_list<float>[12]` | `torch.float32 (12,)` | GELLO 目标 6 维（rad）+ FFG/O6 目标 6 维（0～255） |
| `observation.touch` | Arrow `Array3D<float>` | `torch.float32 (5,10,4)` | 五指原始矩阵压力值，不归一化、不求和 |
| `observation.images.base` | AV1 MP4，metadata shape `(480,640,3)` | `torch.float32 (3,480,640)`，范围 0～1 | D435 全局 RGB；从视频按 Episode 偏移和帧时间解码 |
| `observation.images.wrist` | AV1 MP4，metadata shape `(480,640,3)` | `torch.float32 (3,480,640)`，范围 0～1 | D415 腕部 RGB；从视频按 Episode 偏移和帧时间解码 |
| `timestamp` | `float32` 标量 | `torch.float32` | Episode 内时间，满足 `timestamp = frame_index / fps` |
| `frame_index` | `int64` 标量 | `torch.int64` | Episode 内帧号，每个 Episode 从 0 重新开始 |
| `episode_index` | `int64` 标量 | `torch.int64` | Episode 编号 |
| `index` | `int64` 标量 | `torch.int64` | 整个数据集内连续递增的全局帧号 |
| `task_index` | `int64` 标量 | `torch.int64` | 指向 `meta/tasks.parquet` 的任务编号 |
| `task` | 由 `task_index` 查表得到 | Python `str` | 当前为 `pick up the cube`，不是 `data` Parquet 的独立列 |

`observation.state` 和 `action` 的 12 维顺序固定为：

```text
[
  shoulder_pan, shoulder_lift, elbow,
  wrist_1, wrist_2, wrist_3,
  thumb_flex, thumb_abad, index_flex,
  middle_flex, ring_flex, pinky_flex
]
```

`observation.touch` 的三个轴固定为：

```text
axis 0 / finger: [thumb, index, middle, ring, little]
axis 1 / row:    0..9
axis 2 / column: 0..3
```

图像不是逐帧作为大数组写入 `data` Parquet。LeRobot 先根据 `episode_index` 找到对应视频段，再用 `timestamp` 解码 base/wrist 帧，并把磁盘上的 HWC 图像转换成训练常用的 CHW 浮点张量。

### E.3 一条真实数据示例

下例来自数据集全局 `index=6573`，即 Episode 4 的 `frame_index=357`。该帧五根手指均记录到非零触觉，便于完整展示三维触觉 tensor。state/action 小数仅为文档显示而保留 6 位；触觉矩阵值、索引和任务均来自该真实帧，没有人为填充值。

```json
{
  "index": 6573,
  "episode_index": 4,
  "frame_index": 357,
  "timestamp": 11.9,
  "task_index": 0,
  "task": "pick up the cube",
  "observation.state": [
    -0.434328, -1.235636, 1.943496, -2.703851, -1.341911, 1.148029,
    99.0, 48.0, 172.0, 158.0, 132.0, 134.0
  ],
  "action": [
    -0.437185, -1.239457, 1.932816, -2.693670, -1.333029, 1.147418,
    98.0, 48.0, 166.0, 151.0, 124.0, 127.0
  ],
  "observation.touch": {
    "shape": [5, 10, 4],
    "finger_order": ["thumb", "index", "middle", "ring", "little"],
    "thumb": [
      [0,  0,   0,   0],
      [0, 49,  77,  26],
      [0, 75,  36,   0],
      [0,100,  81,  65],
      [0,110, 110, 121],
      [0, 36, 104,   0],
      [0, 64,  34,   0],
      [0,  0,  25,   0],
      [0,  0,  31,   0],
      [0, 0,  0, 0]
    ],
    "index": [
      [0,  0,   0,  0],
      [0,  0,  70,  0],
      [0,109, 103,  0],
      [0,102,  84, 89],
      [0, 61,  60,  0],
      [0, 81,   0,  0],
      [0,  9,  71,  0],
      [0,  0,  46,  0],
      [0,  0,   0,   0],
      [0,  0,   0,   0]
    ],
    "middle": [
      [0, 0,  0,  0],
      [0, 0, 92, 72],
      [0, 0,  0,  1],
      [0, 0, 22,  7],
      [0, 0, 44, 15],
      [0, 0, 37, 12],
      [0, 0, 21,  6],
      [0, 0, 61, 21],
      [0, 0,  0,  0],
      [0, 0,  0,  0]
    ],
    "ring": [
      [0,  0,   0,  20],
      [0,  0,  74, 146],
      [0,  0, 115, 113],
      [0,  0,  87,   0],
      [0, 70,  49,   0],
      [0, 71,  59,   0],
      [0,  0,   0,   0],
      [0,  0,  30,   0],
      [0,  0,   0,   0],
      [0,  0,   0,   0]
    ],
    "little": [
      [0, 0,  0, 0],
      [0, 0, 67, 0],
      [0, 0, 30, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0]
    ]
  },
  "video_lookup": {
    "observation.images.base": "videos/observation.images.base/chunk-000/file-000.mp4 @ 219.1 s",
    "observation.images.wrist": "videos/observation.images.wrist/chunk-000/file-000.mp4 @ 219.1 s"
  }
}
```

上面的 `observation.touch` 为便于阅读而按五指名称展开；Parquet 中实际保存的是 shape 为 `(5,10,4)` 的三维张量，而不是带 `thumb/index/...` 键的 JSON object。该真实帧五根手指均有响应，共有 55 个非零触觉单元，触觉合值为 3371，最大单元值为 146。

### E.4 推荐回读方式

当前 Conda 环境中默认 TorchCodec 动态库与已安装的 PyTorch/FFmpeg 组合不兼容；这是本机视频解码依赖问题，不是数据文件损坏。可显式使用已经验证可工作的 `pyav` 后端：

```python
from lerobot.datasets.lerobot_dataset import LeRobotDataset

dataset = LeRobotDataset(
    "local/ur5_linkerhand_matrix_touch_dataset",
    video_backend="pyav",
)

sample = dataset[6573]
print(sample["observation.state"].shape)        # torch.Size([12])
print(sample["action"].shape)                   # torch.Size([12])
print(sample["observation.touch"].shape)        # torch.Size([5, 10, 4])
print(sample["observation.images.base"].shape)  # torch.Size([3, 480, 640])
print(sample["observation.images.wrist"].shape) # torch.Size([3, 480, 640])
print(sample["task"])                           # pick up the cube
```
