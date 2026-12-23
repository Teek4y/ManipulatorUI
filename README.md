# 机械臂显示控制终端

这是一个静态 HTML 控制台，用于机械臂视频预览、URDF 状态可视化、键盘/手柄实时控制、控制模式切换和急停。

## 运行

在项目目录启动页面服务（轨迹录制保存功能需要该服务）：

```powershell
python ui_server.py
```

然后打开：

```text
http://127.0.0.1:4173/
```

也可以直接双击：

```text
run_ui.bat
```

该脚本会启动两个后台进程：`ui_server.py`（页面 + 轨迹接口 + RTSP→MJPEG 视频，一个 4173 端口）与 `udp_gateway.py`（WebSocket ↔ UDP 网关，独立可见终端便于观察收发）。输出写入 `logs/ui_server.log`，随后页面会打开 `http://127.0.0.1:4173/`。

页面默认从项目根目录的 `urdf/arm5` 和 `urdf/arm7` 加载两款真实机械臂模型。选择 5 功能机械臂时自动加载 `urdf/arm5`，选择 7 功能机械臂时自动加载 `urdf/arm7`。

推荐使用“本地URDF文件夹”：选择 URDF 与 `meshes` 所在的根目录后，页面会递归查找 `.urdf` 文件，并自动把 `package://.../meshes/*.STL`、`meshes/*.STL` 等 mesh 路径映射到本地文件。

## 文件结构

- `index.html`: 页面入口。
- `styles.css`: 控制台布局与视觉样式。
- `src/main.js`: 页面事件、状态流、控制流和急停逻辑。
- `src/urdf.js`: URDF 解析、关节正方向和 offset、前向运动学。
- `src/renderer.js`: 基于 Three.js 的 URDF/mesh 机械臂状态渲染。
- `src/meshAssets.js`: 本地 URDF 文件夹递归扫描和 mesh 文件路径映射。
- `ui_server.py`: 页面静态资源、轨迹文件接口、RTSP→MJPEG 视频路由（单端口 4173）。
- `src/control.js`: 键盘和 Gamepad API 输入映射。
- `src/network.js`: WebSocket 状态接收、控制发送和状态帧解析。
- `src/trajectory.js`: 轨迹文件扫描、解析、关节名匹配和到位判断。
- `src/video.js`: 视频预览和 RTSP 代理地址模板。
- `config/control-config.json`: 网络、视频、键盘、手柄和关节修正配置。
- `trajectory/*.txt`: 轨迹指令文件。
- `robots/arm5.urdf`, `robots/arm7.urdf`: 默认示例模型。
- `urdf/arm5`, `urdf/arm7`: 默认自动加载的真实机械臂 URDF 包目录。
- `video_gateway.py`: RTSP 拉流与 MJPEG 转码模块，由 `ui_server.py` 调用（不再单独监听端口）。
- `udp_gateway.py`: WebSocket 到 UDP 的指令/反馈网关。
- `run_ui.bat`: Windows 一键启动脚本。

## 进程与数据流

`run_ui.bat` 只起两个 Python 进程：

- `ui_server.py`（HTTP 4173）：页面与静态资源、`/api/trajectory` 轨迹读写、`/api/stream` 与 `/mjpeg` 视频路由（内部调用 `video_gateway` 模块跑 ffmpeg）。
- `udp_gateway.py`：一个 WebSocket 服务（9000，路径 `/state` 与 `/command`）、三个到从端的 UDP 通道（14550 发命令、14551 收反馈、14552 收发现广播）、一条到 Sigma.7 控制台的 TCP 连接（6340）、一个与 Omni 双向通信的 UDP 端口（8002）。

**上行（操作 → 机器人）**：键盘 / 手柄 / Sigma.7 / Omni → 页面算指令（键盘、手柄）或网关算增量（Sigma.7、Omni）→ `encode_command_frame` → `int32 arm + int32 mode + float32[N]` → UDP 14550 → 从机。

**下行（机器人 → 页面）**：从机 → UDP 14551 → 网关 `decode_feedback_packet`（按包长反推关节数与尾部字段）→ 统一 JSON → 广播给所有 `/state` 客户端 → 页面渲染 URDF、关节遥测，并驱动轨迹到位判断。

**旁路（力反馈）**：反馈包里的 `gripper_force` / `gripper_status` → 网关力反馈逻辑 → Sigma.7 走 TCP 6340 的 8 字段力帧、Omni 走 UDP 8002 的 JSON 力帧。Sigma.7 / Omni 接管输入时，页面发来的笛卡尔帧会被网关拒收，保证任一时刻只有一个输入源在写指令。

## UDP 指令与反馈

网页不能直接监听原始 UDP 端口，因此页面连接本机 `udp_gateway.py`，网关再按 `protocal.txt` 与从端进行 UDP 收发：

```text
页面与视频:    http://127.0.0.1:4173/  （/api/stream、/mjpeg 同源）
网关WebSocket: ws://127.0.0.1:9000/state   （状态通道，收反馈）
               ws://127.0.0.1:9000/command （命令通道，发指令）
UDP指令发送:   广播发现后单播到 从机IP:14550
UDP反馈监听:   0.0.0.0:14551（同时接收单播与广播）
从机广播发现:  局域网广播 255.255.255.255:14552
Sigma.7力反馈: TCP 127.0.0.1:6340
Omni 位置/力帧: UDP 0.0.0.0:8002（双向）
```

状态与命令原本各占一个 WebSocket 端口（9001 / 9002），两者握手与帧格式完全相同，
现已合并为同一个 9000 端口，靠连接路径区分角色；页面只需要填一个网关 IP 和端口。
完整的端口清单与每种帧的字节布局见 `protocal.txt`。

`run_ui.bat` 默认使用：

```text
ROBOT_COMMAND_HOST=auto
ROBOT_COMMAND_PORT=14550
ROBOT_FEEDBACK_BIND_HOST=0.0.0.0
ROBOT_FEEDBACK_PORT=14551
ROBOT_DISCOVERY_PORT=14552
```

也可以在 `config/control-config.json` 的 `network.udp` 中调整默认值，或在启动前设置同名环境变量覆盖。状态/控制 WebSocket 断开后，前端会自动重连；点击对应按钮可停止重连。

### 局域网广播模式（无需固定 IP）

上位机与从机在同一局域网内即可通信，不再需要填写对方 IP：

- 从机 `remote_communicator` 节点每秒向 `broadcastAddress:discoveryPort` 广播一次发现报文，报文中带从机名字、机械臂类型、命令端口和反馈端口。
- `udp_gateway.py` 监听 `discoveryPort`，收到报文后自动把命令目标切换到该从机 IP，随后用单播发送命令，避免控制指令被同网段其它设备接收。
- 从机从收到的合法命令源地址学习上位机地址，并把反馈单播回上位机；上位机超过 `~peer_timeout`（默认 3 秒）没有命令流量时，从机自动回退为广播反馈，因此上位机重启或换机器后仍能自动对上。
- 命令目标地址（`commandHost`）支持三种取值：
  - `auto`（默认）/`discovery`：广播发现 + 单播，未发现从机时丢弃命令并打印等待日志；
  - `broadcast`：始终把命令发往 `broadcastAddress:commandPort`；
  - 具体 IPv4（如 `192.168.1.35`）：沿用原来的固定 IP 方式。
- 只接受指定从机时可设置 `discoveryName`（或环境变量 `ROBOT_DISCOVERY_NAME`），留空表示接受局域网内任意一台从机。
- 发现报文超过 `discoveryTimeoutSec`（默认 3 秒）未更新视为从机离线，命令发送会暂停并提示等待。

Windows 侧首次运行需允许防火墙放行 UDP `14551`（反馈）和 `14552`（发现）的入站报文，否则网关收不到从机广播和反馈。若系统没有弹出授权提示，可在管理员命令行执行：

```powershell
netsh advfirewall firewall add rule name="robot-udp-feedback" dir=in action=allow protocol=UDP localport=14551
netsh advfirewall firewall add rule name="robot-udp-discovery" dir=in action=allow protocol=UDP localport=14552
```

页面的“网关IP/网关端口”填写的是本机 WebSocket 网关地址，默认 `127.0.0.1:9000`（状态与控制共用）。从端 UDP 地址不要填在这里，`auto` 模式下无需配置；本机反馈监听端口和地址由 `ROBOT_FEEDBACK_BIND_HOST` / `ROBOT_FEEDBACK_PORT` 配置。

当前二进制 UDP 字节格式为 little-endian：

```text
command:  int32 arm, int32 mode, float32 target...
feedback: int32 arm, float32 joint_position..., float32 joint_current...
```

反馈包在 `joint_current` 后还可附加一个 `int32 gripper_status`：`0=空抓`、`1=正确抓取`、`2=错误抓取`，再往后可附加一个 `float32 gripper_force`（触觉夹持力）。两个字段都只用于 Sigma.7 夹爪力反馈（见下文），网关不再向任何第三方手柄程序转发夹爪状态。

`mode` 编码与 `protocal.txt` 一致：`1=joint`，`2=cartesian`，`3=elbow`，`4=trajectory`。反馈包收到后会转换为页面可解析的 JSON：

```json
{"type":"feedback","arm":7,"joints":[0,0.1,0.2,0,0,0,0],"joint_current":[0,0,0,0,0,0,0]}
```

反馈数据会按实际 UDP 频率接收并参与轨迹到位判断；界面渲染默认通过 `network.stateRenderHz` 限制为 15Hz，避免高频反馈导致 URDF 视图和 DOM 高频刷新。控制指令仍按 `network.sendRateHz` 发送，但“当前指令帧”文本显示通过 `network.commandFrameViewHz` 默认限制为 10Hz。需要更高显示刷新率时可在 `config/control-config.json` 中调大这些值。

### WebSocket 出站队列（避免状态反馈卡死）

`udp_gateway.py` 不再从 UDP 反馈线程直接向浏览器 `sendall`。每个 WebSocket 客户端都有自己的出站队列和专属写线程：

- 广播线程只把帧放进队列就返回，因此单个客户端（浏览器标签页被挂起、系统休眠、网络半断）接收不过来时，不会阻塞反馈线程，其它客户端的状态帧不受影响。
- 队列满时丢弃最旧的帧，保证客户端拿到的始终是最新状态，不会越积越晚。
- 看门狗线程每 0.5 秒巡检一次，某客户端连续写阻塞超过 `writeStallSec`（默认 3 秒）即断开该连接，前端会自动重连并立刻恢复。

相关参数（`config/control-config.json` 的 `network.udp`，也可用同名环境变量覆盖）：

| 参数 | 环境变量 | 默认 | 说明 |
| --- | --- | --- | --- |
| `statePushHz` | `STATE_PUSH_HZ` | `15.0` | 反馈推送到 WebSocket 的限频，收发 30Hz 时减半流量；填 `0` 表示按接收速率全量推送 |
| `writeQueueLen` | `WS_WRITE_QUEUE` | `16` | 每个客户端的出站队列长度（帧），超出后丢最旧帧 |
| `writeStallSec` | `WS_WRITE_STALL_SEC` | `3.0` | 写阻塞超过该秒数即判定客户端卡死并断开 |

另外，`udp_gateway.py` 在可见控制台窗口运行时请不要在该窗口内点击/选中文本（Windows 控制台的“快速编辑模式”会挂起整个进程）。网关自身的高频日志（`gripper_status` 只在状态变化时打印、解码失败日志限频到 5 秒一次）也为此做了收敛。

## 输入监控（四种输入设备互斥）

左下角面板标题为“输入监控”，右上角四个胶囊按钮 **键盘 / 手柄 / Sigma.7 / Omni** 单选：

| 输入源 | 指令由谁生成 | 需要按住空格 | 断流保护 |
| --- | --- | --- | --- |
| 键盘 | 页面按键映射 → `control` 帧 | 否 | 不适用 |
| 手柄 | 页面 Gamepad API 映射 → `control` 帧 | 否 | 不适用 |
| Sigma.7 | 网关按 TCP 6340 的位置帧算增量 | 是 | 0.5 s |
| Omni | 网关按 UDP 8002 的位置帧算增量 | 是 | 0.5 s |

选中某一设备时，其余三路输入在**页面侧就停掉**（`InputController.setEnabled` 关掉键盘/手柄读取，
网关侧丢弃页面发来的笛卡尔帧），所以不会出现两路输入同时写指令。键盘与手柄的操作逻辑、按键映射
完全不变；Sigma.7 / Omni 只有一个动作——**按住空格做增量映射**，面板会实时显示相对位置
`(X, Y, Z)` 与 `Roll`。切换设备、触发急停、窗口失焦、关闭控制通道都会自动松手。

## Sigma.7：增量映射与虚拟力阱

`udp_gateway.py` 会连接本机 Sigma.7 控制台的 TCP `6340` 端口。控制台每帧发送 7 个位置值，网关根据 `F = -Kp * (position - target) - Kd * velocity` 计算 XYZ 反馈力，并对 Alpha、Beta、Gamma 姿态角及夹爪使用 PD 虚拟力阱。各轴力值分别限幅后，网关回传 **8 个字段**：XYZ 力、Alpha/Beta/Gamma 力矩、夹爪力（共 7 个浮点）＋ 夹爪状态（1 个整数）。帧是 ASCII 文本，形如 `<四位长度>Fx Fy Fz Tx Ty Tz Fgripper status`，例如 `00651.500000 -2.250000 0.000000 0.400000 0.000000 0.000000 0.300000 0`。

末尾的整数就是**从端反馈包里的 `gripper_status`**，由 `feedback_loop` 收到反馈时记下（`set_sigma7_robot_gripper_status`），每帧原样透传，不带小数点；状态变化时打印一次 `Sigma.7 force frame gripper_status -> N`（限频 1 s）。从端还没报过（或反馈短时中断）时沿用最近一次的值，从未收到则为 0。注意：若 Sigma.7 侧的解码程序按固定 7 字段解析，需要同步改成读第 8 个字段，否则并入的整数会被忽略或触发字段数校验失败。

XYZ 平移力阱参数为 `stiffness`（N/m）、`damping`（N·s/m）和 `maxForce`（N）。Alpha/Beta/Gamma 姿态角以度计算，角刚度单位为 N·m/deg、角阻尼单位为 N·m/(deg/s)、力矩限幅单位为 N·m。当前 Alpha 为 `0.02 / 0.002 / 0.4`，Beta 与 Gamma 均为 `0 / 0 / 0.4`（刚度 / 阻尼 / 力矩上限）；Alpha 刚度提高后，偏离角度较大时会更快达到限幅。参数可在 `network.sigma7` 中分别调整。现场调试或未连接 Sigma.7 时，将 `enabled` 设为 `false`，或设置环境变量 `SIGMA7_ENABLED=false`。

**Sigma.7 / Omni 的控制量是位置增量，不是速度。** 选中这两种输入源后，页面不再发送任何控制帧，
改由网关按下面的流程生成：

1. 未按空格：**不下发任何指令**（一个 UDP 包都不发，不是发零）。
2. 按下空格的瞬间：取当帧绝对位置作为零点 `(X₀, Y₀, Z₀, R₀, G₀)`，同时把"上次已下发值"
   `reference` 归零。
3. 按住期间：`rel = 当前位置 - 零点`，`delta = rel - reference`，下发 `scale × sign × delta`
   （单帧限幅 `maxStepM` 0.02 m / `maxRollStepDeg` 2.0°），随后 `reference = rel`。
   从端累加的位移因此正好等于 `scale ×` 手柄位移，帧率抖动不会累积漂移。
4. 松开空格（或窗口失焦、急停、命令通道断开）：清零点并补发一帧全零增量，从端立即停住。
5. 断流保护：超过 `deviceTimeoutSec`（缺省 0.5 s）没有新的位置帧，按松开处理并打日志
   `released (device timeout)`；Omni 侧另有 `positionTimeoutSec`（同样缺省 0.5 s）。

比例与限幅在 `network.sigma7` / `network.omni` 的 `positionScale`、`rollScale`、`maxStepM`、
`maxRollStepDeg`；下发频率是 `network.haptic.commandHz`（缺省 50 Hz）。输入面板会实时显示
相对位置 `(X, Y, Z)`、`Roll` 与"已激活/未激活"。

姿态只映射 Roll（Alpha），Pitch/Yaw 恒为 0。**旧的恒速方案已删除**：`targetPosition`、
`positionDeadZone`、`linearVelocityMps`、`rotationInputDeadZoneDeg`、`rollInputDeadZoneDeg`、
`angularVelocityFilterTauSec`、`gammaLimitDeg` 等参数不再参与控制，配置里保留只为兼容旧文件，
不要再用它们调参——现在改比例和限幅即可。

夹爪仍是相对角度的双向滞环：闭合侧 `gripperDeadZoneDeg`（缺省 10°）、张开侧
`gripperOpenDeadZoneDeg`（缺省 2°，滞环 `gripperOpenDeadZoneHysteresisDeg` 1°），
**张开侧必须用小死区**，否则手柄在 `gripperTargetDeg` 以上的几度行程永远越不过阈值，
表现就是"抓取后张不开"；下限幅与力限逻辑保持不变。Omni 侧对应
`gripperOpenDeg` / `gripperCloseDeg` / `gripperNeutralDeg`。

### 夹持力（触觉）反馈

从端 `remote_communicator` 订阅 `/tactile_gripper/response_total/both`，把 `total_z`（`-total_z` 为正挤压，`~tactile_force_sign` 可翻转）作为 float32 追加在 UDP 反馈包尾，包布局为：

```text
<int32 arm> <float32 position×N> <float32 effort×N> <int32 gripper_status> <float32 gripper_force>
```

其中 `N` 取自从端 `~feedback_joint_count`，可能不等于网关按 arm 型号推算的关节数（5/7 混用或单独配置时）。网关按**包长反推**真实关节数与尾部长度（有无 `gripper_status`/`gripper_force`），不再硬套 arm 表；首次识别或布局变化时打印一行 `feedback layout: arm=.. joints=.. bytes=.. tail=..B gripper_status=present|missing`，可据此判断包格式是否对得上。

网关把这股夹持力叠加到 Sigma.7 夹爪力阱的**夹紧单侧**：先扣死区 `gripperTactileDeadband`（原始读数单位，缺省 10，压掉空载漂移），再按 `gripperTactileFilterTauSec`（缺省 0.08 s）做一阶低通，然后用 `gripperForceFeedbackA`（N/原始读数，缺省 0.003）+ `gripperForceFeedbackB` 映射成牛顿，并按 `maxGripperTactileForce`（缺省 0.3 N）单独限幅，最后按 `gripperTactileSlewRateNps`（缺省 2 N/s）斜坡逼近目标。这条力只在夹爪处于夹紧侧才施加：进入门限 `gripperForceFeedbackAngleLimitDeg`（缺省 15°），退出门限为该值 + `gripperForceFeedbackAngleHysteresisDeg`（缺省 4°，即 19°），张开方向完全不施加，避免反馈力顶开操作者的手指。总力仍由 `maxGripperForce`（N）限幅。

`gripperTactileTimeoutSec`（缺省 0.5 s）内没收到新夹持力就按 0 处理，防止从端断流后残留力锁死手柄；`gripperForceFeedbackEnabled=false` 可整体关闭该通路。网关每 2 秒打印一次 `Sigma.7 gripper tactile`，其中 `raw` 是收到的原始读数、`filtered` 是扣死区+滤波后的值、`force(N)` 是最终映射结果、`gate` 表示当前是否落在夹紧侧、`angle(deg)` 是夹爪角度，可据此标定 `A`。

`gripper_status` 会进一步改变夹爪手感：状态 `1`（正确抓取）保留真实夹持力，并在夹爪角严格小于 `gripperButtonEmulationAngleDeg`（缺省 2°）时额外叠加 `gripperButtonEmulationForceN`（缺省 0.3 N），形成按键按下/释放边界；状态 `2`（错误抓取）不再叠加真实触觉力，而是在原有虚拟力阱上固定叠加 1 N，同时停用由真实夹持力驱动的闭合抑制。总力仍受 `maxGripperForce` 限制。

#### 抓取后“脉动力反馈 + 张不开”的成因与对策

真实夹持力接上后，主端和从端构成一个闭环，原来的实现有两个结构性缺陷：

1. **张不开**：夹爪输入死区与闭合侧共用 10°，而手柄在 `gripperTargetDeg` 以上的行程只有几度，偏移最多 +5°，永远越不过死区 → 张开指令不再产生。对策：张开侧独立小死区 `gripperOpenDeadZoneDeg`（缺省 2°）+ 滞环 `gripperOpenDeadZoneHysteresisDeg`（缺省 1°），**纯角度**越过阈值即稳定输出张开。
2. **脉动**，由三个原因叠加：
   - 触觉力门限原来是 15° 硬切换，手柄被反馈力顶到门限附近就反复穿越，力于是**通断跳变** → 加滞环 `gripperForceFeedbackAngleHysteresisDeg`（15° 进 / 19° 出），并配合 `maxGripperTactileForce` 硬限幅与 `gripperTactileSlewRateNps` 斜率限制，力只能斜坡变化；
   - 反馈力（原实现可达 1 N 以上）远大于夹爪力阱刚度（`gripperStiffness` 0.04 N/deg），会把手柄整段推出手柄行程，与指令死区构成自激 → 除上述限幅外，还要在**闭合判断**里扣掉力反馈造成的位置偏置（≈ appliedForce / `gripperStiffness`，由 `gripperTactileBiasMaxDeg` 缺省 4° 限幅，防止偏置吃掉闭合死区）。张开判断用原始偏移（纯角度），若也用扣偏置后的偏移，“有力 → 偏置大 → 到不了张开阈值 → 松不开 → 力不降”会死锁；为防止反馈力顶进张开区，触觉力的退出角会被自动夹到 `gripperTargetDeg + gripperOpenDeadZoneDeg - 1°` 以下（缺省 21° 以下，实际 19°），反馈力到不了张开阈值；
   - 主端以**恒速**闭合指令驱动机器人，从端柔顺控制器在 `total_z_threshold`(300) 附近“夹紧—回退”循环，夹持力呈锯齿 → 网关侧按实测力做**闭合抑制**：力达到 `gripperCloseForceLimit`（缺省 250 原始读数）后不再下发闭合指令，回落到 `gripperCloseForceReleaseRatio`（缺省 0.85，即 212.5）以下才恢复，带滞环不会抖；夹持力超时/从未收到时不抑制，避免断流时夹爪永远闭不上。
   - 反过来，**夹到底时必须保持闭合**：夹爪角 ≤ `gripperCloseForceBypassAngleDeg`（缺省 3°，回差 `gripperCloseForceBypassHysteresisDeg` 缺省 1°，回升到 4° 以上才重新受力限约束）时，忽略 `gripperCloseForceLimit`，**无论反馈力多大都继续下发闭合指令**。原因是这一路闭合指令的职责是“持续夹住”，限力由从端柔顺控制器（`total_z_threshold`）完成；主端一感到力就撤掉闭合，等于替从端限力，夹持会时断时续、物体握不稳。判断用的是原始角度（手柄真实位置），与触觉力偏置无关。

现场调参顺序：先看 `Sigma.7 gripper tactile` 的 `raw` 幅值，把 `gripperCloseForceLimit` 定在从端 `total_z_threshold`（300）的 0.8 倍左右；再调 `gripperForceFeedbackA`，使满夹持时 `force(N)` 达到 0.2~0.3 N（不要超过 `maxGripperTactileForce`）；仍有脉动就把 `gripperTactileSlewRateNps` 降到 1.0、`gripperTactileFilterTauSec` 加到 0.12；若发现夹到底后闭合指令仍被力限撤掉，调大 `gripperCloseForceBypassAngleDeg`（必须小于闭合死区 `gripperDeadZoneDeg`，否则夹到底的区间会被死区吃掉）；松手后若看到夹爪仍在动，看 `Sigma.7 control` 行里的 `raw`/`tactileBias`/`rate`/`openLatch`/`closeBlocked`/`closeForceBypass` 判断是死区不足、力反馈偏置过大，还是夹到底强制闭合在起作用。

## Omni 手柄（UDP 8002）

Omni 走一个 UDP 端口双向通信，和 Sigma.7 的 TCP 6340 是两套独立设备，在输入面板的四种输入设备里互斥选择。

**位置帧（Omni → 本机）** 固定 24 字节，小端：`"omni"` + 5 个 float32（X/Y/Z 单位 m，
Roll/Gripper 单位 °）。网关在 `0.0.0.0:8002` 收，校验长度、magic、有限性与量级后喂给增量映射桥。

**力控制帧（本机 → Omni 驱动）** 一条 UDP 报文一个 JSON 对象，缺省 100 Hz：

```json
{"type": "force_feedback", "version": 1, "sequence": 1234, "forces_N": [0, 0, -0.4, 0, 0]}
```

驱动侧校验：报文 ≤ 4096 字节、UTF-8、JSON 对象、`type` 精确为 `force_feedback`、`version`
精确为 `1`（`1.0` 可以，`"1"` 不行）、`sequence` 为非 bool 的 uint32 且按 2³² 环形比较必须
比上一包新（旧包/重包静默丢弃）、`forces_N` 长度恰好 5 且均为有限浮点。`sequence` 就是
"哪一帧最新"的局部时间戳，网关每发一帧自增 1。

力的来源目前只有从端反馈包尾的夹持触觉力：`Fz = -clamp(forceGain × |gripper_force|, 0, forceMaxN)`，
其余四维为 0；未激活、未选 Omni、或触觉数据超过 2 s 未更新时整帧归零。要接别的力源
（位姿误差、避障斥力等），改 `HapticBridge.omni_force_vector()` 一处即可。

目标地址 `forceHost` 缺省 `auto`，`forcePort` 缺省 `auto`，网关按位置报文的来源自动判断部署方式：

| 部署方式 | 判定依据 | 力帧发往 | 日志 mode |
| --- | --- | --- | --- |
| 驱动在局域网另一台机器 | 来源 IP 不是本机地址 | `来源IP:forcePort`（缺省 8002） | `lan` |
| 驱动与显控同机、驱动从其它端口发 | 来源 IP 是本机地址，且来源端口 ≠ `positionPort` | `来源IP:来源端口` | `loopback` |
| 驱动与显控同机、端口撞车 | 来源端口 == `positionPort` | 若 `forcePort` 显式填了别的端口就发 `127.0.0.1:forcePort`（`loopback-fixed`）；否则无法回送，日志与面板提示改端口 | — |

所以同机部署时**驱动应该绑定一个和显控不同的本地端口**（例如 8003）来发位置帧，网关会把力帧
回送到那个源端口；占用 `positionPort` 本身会让显控的监听 bind 失败（Windows 上直接报
WinError 10013），日志会提示改驱动端口或改 `positionPort`。想固定目标，就把 `forceHost`
写成具体 IP、`forcePort` 写成具体端口，此时判定为 `configured`，不再自动推导。

方向系数 `signX/signY/signZ` 缺省 `-1/-1/+1`（与 Sigma.7 一致），真机上若前后左右反了，
只改配置即可，不用动代码。

## URDF 与 Mesh 可视化

右上角“URDF可视化”窗口使用 Three.js 渲染：

- 点击“本地URDF文件夹”选择包含 URDF 和 mesh 的根目录。
- 页面递归查找 URDF 文件，优先选择 `.urdf`。
- mesh 路径支持 `package://包名/meshes/file.STL`、`meshes/file.STL`、`./meshes/file.STL`。
- 当前内置 mesh 解析支持 ASCII STL 和 Binary STL。
- 右上角可切换“透视”和“正交”视图。
- 顶部“基座朝向”提供 X+、X-、Y+、Y-、Z+、Z- 六个方向，用于把 URDF 基座本地 +Z 轴对齐到所选世界轴。
- 鼠标拖拽旋转视角，滚轮缩放。

如果只选择单个 URDF 文件，浏览器无法读取其相邻 mesh 文件，页面会显示骨架/基础几何；需要完整 3D mesh 时请选择文件夹。

## 控制发送

控制通道对页面仍是 WebSocket，实际发往从端的是 `udp_gateway.py` 编码后的 UDP 二进制包：

```text
ws://<网关IP>:<网关端口>/command    默认 127.0.0.1:9000
```

状态通道用同一个端口、不同路径：`ws://<网关IP>:<网关端口>/state`。所有命令帧与反馈帧的完整字段表见 `protocal.txt`。

末端位姿控制帧（键盘、手柄共用同一种格式，位姿统一放在 `velocity` 对象里；Sigma.7/Omni 的帧由网关自行生成）：

```json
{
  "type": "control",
  "mode": "cartesian",
  "robotType": "7",
  "velocity": {
    "x": 0,
    "y": 0,
    "z": 0,
    "roll": 0,
    "pitch": 0,
    "yaw": 0,
    "gripper": 0
  }
}
```

网关按 `protocal.txt` 的固定顺序取目标值：`arm=7` 取 `x, y, z, roll, pitch, yaw, gripper`（7 个 float32），`arm=5` 取 `x, y, z, roll, gripper`（5 个 float32）。**5 功能机械臂的末端位姿模式同样下发 `roll`**，键盘左/右方向键即对应 roll。缺键会直接报 `cartesian target for arm N is missing keys`，不会再静默按 0 发送；旧的 `delta` 字段仍兼容。

5 功能机械臂不支持 `pitch`/`yaw`（前端会强制置 0，网关也只取 5 个值），键盘上的 pitch/yaw 键（i/k/j/l）在配置里带 `robot: "7"`，只在 7 功能机械臂上生效。roll 与夹爪不要加 `robot` 限制，否则 5 功能机械臂上这两个轴会被映射过滤掉、按键完全无响应。

关节空间控制帧：

```json
{
  "type": "control",
  "mode": "joint",
  "robotType": "5",
 "velocities": [0, 0, 0, 0, 0]
}
```

轨迹指令帧：

```json
{
  "type": "trajectory",
  "mode": "trajectory",
  "robotType": "7",
  "file": "Extend.txt",
  "pointIndex": 0,
  "pointNumber": 1,
  "pointCount": 12,
  "jointNames": ["joint_1", "joint_2"],
  "joints": [0, 0.2],
  "target": {
    "joint_1": 0,
    "joint_2": 0.2
  }
}
```

轨迹文件放在 `trajectory/` 目录，后缀为 `.txt`。第一行为关节名表头，第二行为起始姿态，第三行开始才是需要依次发送的目标点位。7 功能机械臂轨迹每行必须包含 6 个关节期望位置，5 功能机械臂轨迹每行必须包含 4 个关节期望位置。支持空格、制表符、逗号或分号分隔。

轨迹指令面板支持根据从端关节反馈录制轨迹。开始录制时的反馈作为起始姿态，之后按设定的采样间隔记录发生变化的关节位置；停止后可自定义 `.txt` 文件名并保存到 `trajectory/` 目录，保存成功后文件会自动加入轨迹下拉框。已有同名文件不会被覆盖。

启动轨迹前，页面会先用从端反馈关节角校验当前机械臂是否满足第二行起始姿态；若误差超过“到位容差”，不会发送后续目标点，并在界面抛出警告。起始姿态校验通过后，页面发送第三行目标点；收到反馈并判断全部轨迹关节误差小于“到位容差”后，再发送下一行点位。

急停帧：

```json
{
  "type": "estop",
  "mode": "joint",
  "velocities": [0, 0, 0, 0, 0]
}
```

## RTSP 视频

浏览器通常不能直接播放 `rtsp://`。在左上角视频地址栏输入 RTSP 地址后，前端会请求同源的视频路由：

```text
http://127.0.0.1:4173/api/stream?url=<encoded rtsp url>
```

`ui_server.py` 调用 `video_gateway` 模块里的 ffmpeg 管道，把 RTSP 转为 MJPEG，前端再通过 `<img>` 标签低延迟预览。视频不再单独占一个端口（原 8082 已并入 4173），因此也没有跨端口 CORS 问题。

默认配置在 `config/control-config.json`，写的是相对路径，跟随页面同源：

```json
"gatewayApi": "/api/stream?url={encodedUrl}"
```

需要系统安装 ffmpeg，或把 `ffmpeg.exe` 放在项目目录，或设置 `FFMPEG_PATH`。现场也可以接入 RTSP 转 WebRTC、HLS、MJPEG 或其他 HTTP/WebSocket 代理，然后在页面选择对应传输方式。

## USB 相机

视频预览的“传输”下拉框选择“本地USB相机”后，点击“打开”会通过浏览器 `getUserMedia` 拉取本机 USB 摄像头画面。该模式会忽略地址栏内容，并在切换到其他视频来源时自动释放摄像头。

视频预览右上角的“旋转90°”按钮可将当前画面顺时针旋转 90 度，连续点击会在 0/90/180/270 度之间切换，RTSP、MJPEG 和 USB 相机预览都支持。

## 关节修正

机械臂反馈坐标系和 URDF 不一致时，修改：

```json
"jointSigns": [1, 1, 1, 1, 1],
"jointOffsets": [0, 0, 0, 0, 0]
```

关节反馈列表显示从端原始角度值；URDF 渲染使用的修正角度为：

```text
displayed = raw * jointSigns[index] + jointOffsets[index]
```

URDF 渲染前会将该角度转换为弧度。`jointOffsets` 仍按角度填写。
