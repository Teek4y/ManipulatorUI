# 机械臂显控终端网络通信接口说明

本文档基于当前工程源码（`ui_server.py`、`video_gateway.py`、`udp_gateway.py`、`config/control-config.json`、`src/network.js`、`src/control.js`、`src/main.js`、`src/video.js`、`src/renderer.js`）整理，完整列出系统使用的所有网络通信接口、源/目的端、端口号及数据包格式。

---

## 一、网络接口总览表

| 序号 | 协议 | 默认端口 / 路径 | 源（发送方） | 目的（接收/监听方） | 传输内容与用途 | 配置入口（环境变量 / 配置文件） |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | HTTP | `127.0.0.1:4173` | 浏览器 | `ui_server.py` | 静态页面/URDF/轨迹文件读取、轨迹列表与保存 API、RTSP→MJPEG 视频流、健康检查 | `UI_SERVER_HOST`、`UI_SERVER_PORT` |
| 2 | WebSocket | `ws://127.0.0.1:9000/state` | `udp_gateway.py` ↔ 浏览器 | `udp_gateway.py`（监听） | 下行广播机械臂状态反馈、主端设备状态、网关自生成指令；上行仅 `ping` | `UDP_GATEWAY_HOST`/`wsHost`、`UDP_WS_PORT`/`wsPort` |
| 3 | WebSocket | `ws://127.0.0.1:9000/command` | 浏览器 ↔ `udp_gateway.py` | `udp_gateway.py`（监听） | 上行下发控制指令、轨迹点、急停/解除急停、模式/输入源/激活/速度调参；下行返回发送回执 | 同上（单端口按路径分流） |
| 4 | UDP | `*:14550` | `udp_gateway.py` | 从机 `remote_communicator` | 主端控制命令帧（`b"ctl"` 小端二进制） | `ROBOT_COMMAND_HOST`/`commandHost`、`ROBOT_COMMAND_PORT`/`commandPort` |
| 5 | UDP | `0.0.0.0:14551` | 从机 `remote_communicator` | `udp_gateway.py` | 从端状态反馈帧（`b"sfb"` 二进制 / 兼容无魔数二进制 / JSON） | `ROBOT_FEEDBACK_BIND_HOST`/`feedbackBindHost`、`ROBOT_FEEDBACK_PORT`/`feedbackPort` |
| 6 | UDP | `0.0.0.0:14552`（广播） | 从机 `remote_communicator` | `udp_gateway.py` | 从机局域网发现信标（`b"RCD1"` 34 字节广播报文） | `ROBOT_DISCOVERY_PORT`/`discoveryPort`、`ROBOT_BROADCAST_ADDRESS`/`broadcastAddress` |
| 7 | TCP | `127.0.0.1:6340` | `udp_gateway.py` ↔ Sigma.7 控制台 | Sigma.7 控制台（监听） | 4 位长度前缀 ASCII 双向帧：控制台上报 7 维位置，网关回传 7 维力/力矩 + `gripper_status` | `SIGMA7_HOST`/`sigma7.host`、`SIGMA7_PORT`/`sigma7.port` |
| 8 | UDP | `0.0.0.0:8002` | Omni 驱动 | `udp_gateway.py` | Omni 绝对位置反馈帧（`b"omni"` 24 字节小端二进制） | `OMNI_BIND_HOST`/`omni.host`、`OMNI_POSITION_PORT`/`omni.positionPort` |
| 9 | UDP | `*:8003` | `udp_gateway.py` | Omni 驱动 | Omni 力控制反馈帧（`b"force_feedback"` 42 字节小端二进制） | `OMNI_FORCE_HOST`/`omni.forceHost`、`OMNI_FORCE_PORT`/`omni.forcePort` |
| 10 | RTSP | `192.168.1.168:8554/0`（示例） | 网络相机 / RTSP 流媒体 | `video_gateway.py`（`ffmpeg`） | 相机原始视频流输入，经 `ffmpeg` 转码为 MJPEG | UI 输入框 / `video.defaultUrl`、`VIDEO_RTSP_TRANSPORT` |
| 11 | HTTP（可选） | `127.0.0.1:8888` | 浏览器 | 外部视频代理服务 | 仅当视频传输选 `proxy` 时使用的自定义代理模板 | `video.proxyTemplate` |
| 12 | HTTPS（外网） | `cdn.jsdelivr.net:443` | Three.js CDN | 浏览器（`src/renderer.js`） | 加载 `three@0.163.0/build/three.module.js` 3D 渲染库 | 硬编码于 `src/renderer.js` |

---

## 二、通信架构与数据流拓扑

```text
  [浏览器前端 index.html + src/*.js]
      │                     ▲                    │
      │ HTTP :4173          │ WS :9000/state     │ WS :9000/command
      ▼                     │                    ▼
  [ui_server.py]       [         udp_gateway.py         ]
      │                 ├──► UDP :14550 (控制帧 ctl) ──► [从机 remote_communicator]
      │ video_gateway   │◄── UDP :14551 (反馈帧 sfb) ◄── [从机 remote_communicator]
      │ (ffmpeg)        │◄── UDP :14552 (发现包 RCD1)◄── [从机广播 255.255.255.255]
      ▼                 ├──► TCP :6340  (力帧 ASCII) ──► [Sigma.7 控制台]
  [RTSP 相机 :8554]     │◄── TCP :6340  (位置 ASCII) ◄── [Sigma.7 控制台]
                        │◄── UDP :8002  (位置 omni)  ◄── [Omni 驱动]
                        └──► UDP :8003  (力帧 42B)   ──► [Omni 驱动]
```

---

## 三、HTTP 接口（`ui_server.py`，默认 `127.0.0.1:4173`）

- **源**：浏览器前端
- **目的**：本机 `ui_server.py`（`ThreadingHTTPServer`）
- **缓存与 CORS**：`.html`/`.js`/`.css`/`.json`/目录、`/api/*`、`/health` 响应均带 `Cache-Control: no-store`；`OPTIONS` 返回 `Access-Control-Allow-Origin: *`、`Access-Control-Allow-Methods: GET, POST, OPTIONS`。

### 3.1 静态资源与目录

| 方法 | 路径 | 说明 |
| --- | --- | --- |
| `GET` | `/` | 返回 `index.html` |
| `GET` | `/styles.css`、`/src/*.js`、`/config/*.json` | 样式、前端 ES 模块、配置 JSON |
| `GET` | `/urdf/**`、`/robots/**` | URDF 描述文件与 `.STL` 网格资源 |
| `GET` | `/trajectory/arm5/<file>`、`/trajectory/arm7/<file>` | 下载指定机械臂的 `.txt`/`.csv` 轨迹文件 |

### 3.2 `GET /health`

- **目的**：检查页面服务与 `ffmpeg` 状态。
- **响应数据包（JSON `200`）**：

```json
{
  "ok": true,
  "uiPort": 4173,
  "video": {
    "ok": true,
    "ffmpeg": true,
    "ffmpegPath": "ffmpeg",
    "rtsp_transport": "udp",
    "mjpeg_quality": "7",
    "chunk_size": 4096
  }
}
```

### 3.3 `GET /api/trajectories?arm=5|7`

- **目的**：列出指定机械臂（`trajectory/arm5` 或 `trajectory/arm7`，非法 `arm` 默认归一化为 `"7"`）下的 `.txt` 与 `.csv` 轨迹文件。
- **响应数据包（JSON `200`）**：

```json
{
  "ok": true,
  "arm": "7",
  "folder": "trajectory/arm7",
  "files": ["1. 抓小车预备.txt", "RecordedTrajectory.txt"]
}
```

### 3.4 `POST /api/trajectory`

- **目的**：将前端录制的轨迹文本保存到 `trajectory/arm5/` 或 `trajectory/arm7/`（不覆盖同名文件）。
- **请求体（JSON，大小限制 `0 < size <= 5 MB`）**：

```json
{
  "arm": "7",
  "fileName": "RecordedTrajectory.txt",
  "text": "joint1\tjoint2\t...\n-90\t-90\t...\n-88\t-85\t..."
}
```

  - 也兼容 `robotType` 字段代替 `arm`；`fileName` 若不以 `.txt` 或 `.csv` 结尾则自动补 `.txt`。
- **响应数据包**：
  - `201 Created`：`{"ok": true, "fileName": "RecordedTrajectory.txt", "arm": "7", "folder": "trajectory/arm7"}`
  - `400 Bad Request`：格式错误、行数不足 2 行或文件名非法
  - `409 Conflict`：目标文件已存在
  - `413 Payload Too Large`：请求体为空或超过 5 MB

### 3.5 `GET /api/stream?url=<encoded_rtsp>`

- **目的**：校验 RTSP 地址并返回同源 MJPEG 流播放路径。
- **校验规则**：`url` 必须以 `rtsp://` 开头（忽略大小写），否则返回 `400 {"ok": false, "error": "Only rtsp:// URLs are accepted"}`。
- **响应数据包（JSON `200`）**：

```json
{
  "ok": true,
  "type": "mjpeg",
  "url": "/mjpeg?url=rtsp%3A%2F%2F192.168.1.168%3A8554%2F0"
}
```

### 3.6 `GET /mjpeg?url=<encoded_rtsp>`

- **目的**：`video_gateway.py` 启动 `ffmpeg` 低延迟拉取 RTSP 流并实时转码为 MJPEG。
- **响应头**：
  - `Content-Type: multipart/x-mixed-replace; boundary=ffmpeg`
  - `Cache-Control: no-store, no-cache, must-revalidate, max-age=0`
  - `Connection: close`
- **响应体**：`--ffmpeg` 分隔的连续 JPEG 图像分块流（单次写 `CHUNK_SIZE`，默认 4096 字节），连接断开时终止 `ffmpeg` 子进程。

---

## 四、WebSocket 接口（`udp_gateway.py`，默认 `ws://127.0.0.1:9000`）

遵循 RFC 6455，状态通道与命令通道共用 9000 端口，按请求路径区分角色（Ping `0x9` 自动回复 Pong `0xA`，文本帧 `0x1` 承载 UTF-8 JSON）：
- `/command`（或 `/cmd`）：命令通道
- `/state`（或 `/` 兼容）：状态通道

### 4.1 建连握手后网关主动下发（源：`udp_gateway.py` → 目的：浏览器）

- **状态通道 `/state`**：

```json
{
  "type": "gateway",
  "role": "state",
  "udpListen": "0.0.0.0:14551",
  "sigma7Connected": false,
  "omniConnected": false,
  "inputSource": "keyboard"
}
```

- **命令通道 `/command`**：

```json
{
  "type": "gateway",
  "role": "command",
  "udpTarget": "192.168.1.35:14550"
}
```

> 若 `commandHost` 为 `auto` 且尚未发现从机，`udpTarget` 为 `"discovery-pending"`。

### 4.2 `/command` 上行控制帧（源：浏览器 → 目的：`udp_gateway.py`）

1. **关节空间绝对位置（`mode = "joint_abs"`, mode=1）**：

```json
{
  "type": "control",
  "mode": "joint_abs",
  "robotType": "7",
  "timestamp": 1765000000000,
  "target": [0.0, -45.0, 30.0, 0.0, 0.0, 0.0, 10.0]
}
```

2. **轨迹逐点指令（`mode = "joint_abs"`, mode=1）**：

```json
{
  "type": "trajectory",
  "mode": "joint_abs",
  "robotType": "7",
  "timestamp": 1765000000000,
  "file": "1. 抓小车预备.txt",
  "pointIndex": 0,
  "pointNumber": 1,
  "pointCount": 3,
  "jointNames": ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
  "joints": [-87.0, -30.6, 0.0, 174.0, 90.0, -80.5],
  "gripper": 10.0,
  "target": {"joint1": -87.0, "joint2": -30.6},
  "tolerance": 0.01
}
```

  - 注：若 `joints` 为 `N-1` 维（7 轴文件 6 列 / 5 轴文件 4 列），网关会按 `gripper` 字段（或最近反馈末位关节角）补齐为 `N` 维再发送 UDP `mode=1`。

3. **关节空间速度控制（`mode = "joint_vel"`, mode=2）**：

```json
{
  "type": "control",
  "mode": "joint_vel",
  "robotType": "7",
  "timestamp": 1765000000000,
  "velocities": [0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
}
```

4. **末端空间绝对位置（`mode = "carte_abs"`, mode=3）**：

```json
{
  "type": "control",
  "mode": "carte_abs",
  "robotType": "7",
  "timestamp": 1765000000000,
  "target": {"x": 0.3, "y": 0.1, "z": 0.2, "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "gripper": 10.0}
}
```

  - 5 功能臂 `target` 键为 `["x", "y", "z", "roll", "gripper"]`。

5. **末端空间位置速度（`mode = "carte_vel"`, mode=4）**：

```json
{
  "type": "control",
  "mode": "carte_vel",
  "robotType": "7",
  "timestamp": 1765000000000,
  "velocity": {"x": 0.02, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "gripper": 0.0}
}
```

6. **末端空间位置增量（`mode = "carte_inc"`, mode=5，主要由网关侧 Sigma.7/Omni 生成，支持 JSON 协议透传）**：

```json
{
  "type": "control",
  "mode": "carte_inc",
  "robotType": "7",
  "increment": {"x": 0.01, "y": 0.0, "z": 0.0, "roll": 15.0, "pitch": 0.0, "yaw": 0.0, "gripper": 12.0}
}
```

7. **肘部空间位置速度（`mode = "elbow_vel"`, mode=6，仅 7 功能臂）**：

```json
{
  "type": "control",
  "mode": "elbow_vel",
  "robotType": "7",
  "timestamp": 1765000000000,
  "velocity": {"x": 0.02, "y": 0.0, "z": 0.0}
}
```

8. **急停与解除急停（`type = "estop"` / `"estop_release"`）**：

```json
{
  "type": "estop",
  "mode": "joint_abs",
  "robotType": "7",
  "timestamp": 1765000000000,
  "target": [0.0, -45.0, 30.0, 0.0, 0.0, 0.0, 10.0],
  "joints": [0.0, -45.0, 30.0, 0.0, 0.0, 0.0, 10.0]
}
```

```json
{
  "type": "estop_release",
  "robotType": "7",
  "timestamp": 1765000000000
}
```

  - `estop` 强制走 `mode=1 (joint_abs)`，下发按下瞬间的当前关节角度一次，同时锁定主端（Sigma.7 / Omni）停止发帧；前端无反馈时可省略 `target`，由网关使用 `LAST_FEEDBACK_JOINTS[arm]` 补齐；`estop_release` 解除网关侧主端锁定。

9. **辅助控制帧（不下发 UDP，仅同步网关上下文）**：
  - 切换输入设备：`{"type": "input_source", "source": "keyboard|gamepad|sigma7|omni", "robotType": "7", "mode": "carte_vel"}`
  - 主端空格激活/松开：`{"type": "haptic_engage", "engaged": true}`
  - 速度参数同步：`{"type": "tuning", "linearSpeed": 0.02, "angularSpeed": 0.2, "jointSpeed": 0.2}`
  - 模式切换通知：`{"type": "mode", "mode": "carte_vel", "robotType": "7", "timestamp": 1765000000000}`

- **`/command` 下行回执（源：`udp_gateway.py` → 目的：浏览器）**：
  - UDP 发送成功：`{"ok": true, "type": "udp_command", "bytes": 39, "udpTarget": "192.168.1.35:14550"}`
  - 忽略：`{"ok": true, "ignored": true}` 或 `{"ok": true, "ignored": "sigma7 haptic mapping is active"}`
  - 激活/切换/调参/解除急停确认：`{"ok": true, "type": "haptic_engage", "engaged": true, "reason": ""}` 等
  - 异常：`{"ok": false, "error": "原因描述"}`

### 4.3 `/state` 下行广播与心跳

- **上行心跳**：浏览器发送纯文本 `"ping"` → 网关回复 `{"type": "pong", "timestamp": 1765000000000}`。
- **下行状态反馈（限频 `STATE_PUSH_HZ`，默认 15 Hz）**：

```json
{
  "type": "feedback",
  "arm": 7,
  "robotType": "7",
  "joints": [0.0, 0.1, 0.2, 0.0, 0.0, 0.0, 0.0],
  "joint_position": [0.0, 0.1, 0.2, 0.0, 0.0, 0.0, 0.0],
  "joint_current": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  "end_effector_pose": {"x": 0.3, "y": 0.1, "z": 0.2, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
  "has_end_effector_pose": true,
  "wrench": {"fx": 0.0, "fy": 0.0, "fz": 0.0, "mx": 0.0, "my": 0.0, "mz": 0.0},
  "has_wrench": true,
  "gripper_status": 1,
  "gripper_force": 12.5,
  "has_gripper_force": true,
  "encoding": "sfb-le",
  "source": "192.168.1.35:14551",
  "timestamp": 1765000000000
}
```

- **下行 Sigma.7 / Omni 连接状态**：`{"type": "sigma7_status", "connected": true}`、`{"type": "omni_status", "connected": true}`
- **下行主端设备坐标状态（限频 `HAPTIC_STATE_HZ`，默认 20 Hz）**：

```json
{
  "type": "haptic_state",
  "source": "sigma7",
  "mode": "carte_inc",
  "haptic": true,
  "connected": true,
  "engaged": true,
  "absolute": {"x": 0.012, "y": -0.004, "z": 0.031, "alpha": 15.0, "beta": 1.2, "gamma": -3.0, "roll": 15.0, "gripper": 18.0},
  "relative": {"x": 0.005, "y": -0.002, "z": 0.010},
  "roll": 15.0,
  "gripper": 18.0,
  "forceTarget": "127.0.0.1:8003 (loopback)"
}
```

- **下行网关生成的主端控制帧回显**：

```json
{
  "type": "sigma7_command",
  "frame": {"type": "haptic_control", "mode": "carte_inc", "robotType": "7", "increment": {"x": -0.005, "y": 0.002, "z": 0.01, "roll": -15.0, "pitch": 1.2, "yaw": -3.0, "gripper": 18.0}},
  "bytes": 39,
  "udpTarget": "192.168.1.35:14550"
}
```

---

## 五、主从 UDP 控制接口（端口 `14550`）

- **源**：`udp_gateway.py`（目标策略由 `commandHost` 决定：`auto`/`discovery` 经 14552 发现后单播；`broadcast` 发 `255.255.255.255`；固定 IP 单播）
- **目的**：从机 `remote_communicator` 监听 `UDP 14550`
- **编码格式**：小端序紧凑二进制（`<3sii` + `f` × N）

```text
offset 0    char[3]   magic    固定 b"ctl"（3 字节纯 ASCII，无 '\0'）
offset 3    int32     arm      机械臂自由度：5 或 7
offset 7    int32     mode     控制模式代码：1~6
offset 11   float32[] target   控制目标数组（N 个 float32）
```

### 全部 11 种 `(arm, mode)` 数据包布局

| arm | mode | 名称 | target 个数 | 总字节数 | target 元素顺序与语义 |
| --- | --- | --- | --- | --- | --- |
| 7 | 1 | `joint_abs` | 7 | 39 B | `q1 q2 q3 q4 q5 q6 q7`（含轨迹指令与急停） |
| 7 | 2 | `joint_vel` | 7 | 39 B | `dq1 dq2 dq3 dq4 dq5 dq6 dq7` |
| 7 | 3 | `carte_abs` | 7 | 39 B | `x y z roll pitch yaw gripper` |
| 7 | 4 | `carte_vel` | 7 | 39 B | `vx vy vz vroll vpitch vyaw v7` |
| 7 | 5 | `carte_inc` | 7 | 39 B | `dx dy dz droll dpitch dyaw d7` |
| 7 | 6 | `elbow_vel` | 3 | 23 B | `vx vy vz` |
| 5 | 1 | `joint_abs` | 5 | 31 B | `q1 q2 q3 q4 q5`（含轨迹指令与急停） |
| 5 | 2 | `joint_vel` | 5 | 31 B | `dq1 dq2 dq3 dq4 dq5` |
| 5 | 3 | `carte_abs` | 5 | 31 B | `x y z roll gripper` |
| 5 | 4 | `carte_vel` | 5 | 31 B | `vx vy vz vroll v5` |
| 5 | 5 | `carte_inc` | 5 | 31 B | `dx dy dz droll d5` |

---

## 六、主从 UDP 反馈接口（端口 `14551`）

- **源**：从机 `remote_communicator`（`discovery` 模式下仅接收当前配对从机 IP 的报文）
- **目的**：`udp_gateway.py` 监听 `0.0.0.0:14551`

### 6.1 新版协议格式（魔数 `b"sfb"`，自动识别大小端）

```text
offset 0        char[3]   magic              固定 b"sfb"（3 字节纯 ASCII，无 '\0'）
offset 3        int32     arm                5 或 7
offset 7        float32   q[N]               N=arm 个关节角度
offset 7+4N     float32   i[N]               N=arm 个关节电流
[可选]          float32   end_effector_pose  arm=7 为 6 个 (x,y,z,roll,pitch,yaw)；arm=5 为 4 个 (x,y,z,roll)
[可选]          float32   wrench[6]          fx fy fz mx my mz
[可选]          float32   gripper_force      fg（夹持触觉力，正值为挤压）
[可选]          int32     gripper_status     0=空抓, 1=正确抓取, 2=错误抓取（范围 0~15）
```

- **完整包总长**：`arm=7` 为 `7 + 56 + 24 + 24 + 4 + 4 = 119 字节`；`arm=5` 为 `7 + 40 + 16 + 24 + 4 + 4 = 95 字节`。
- **缺省字段兼容**：按包长自动识别以下组合（对应尾部剩余字节 `rem = len - (7 + 8N)`）：
  - `rem == (pose_len + 8) * 4`：`pose + wrench + fg + gripper_status`（完整包）
  - `rem == (pose_len + 7) * 4`：`pose + wrench + (gripper_status | fg)`
  - `rem == (pose_len + 6) * 4`：`pose + wrench`
  - `rem == (pose_len + 2) * 4`：`pose + fg + gripper_status`
  - `rem == (pose_len + 1) * 4`：`pose + (gripper_status | fg)`
  - `rem == pose_len * 4`：仅 `pose`
  - `rem == 8`：无 `pose`/`wrench`，仅 `fg + gripper_status`
  - `rem == 4`：无 `pose`/`wrench`，仅 `gripper_status` 或 `fg`
  - `rem == 0`：仅 `q[N] + i[N]`
- **缺失 / NaN 规则**：若 `pose` 缺失或含 `NaN/Inf`，`has_end_effector_pose=false`（前端禁用 `carte_abs`）；若 `wrench` 或 `fg` 缺失或为 `NaN/Inf`，对应标志为 `false`（不影响键盘/手柄，仅无法提供对应力反馈）。

### 6.2 旧版无魔数兼容格式 & JSON 调试格式

- **旧版无魔数二进制**：`<arm:int32><q:float32×K><i:float32×K>[gripper_status:int32][gripper_force:float32]`（`arm ∈ {5,7}`，按包长反推 `K`）。
- **JSON 对象格式**：支持 `arm`/`robotType`、`joint_position`/`joints`、`joint_current`/`currents`、`end_effector_pose`/`pose`、`wrench`、`gripper_force`/`fg`、`gripper_status`；也支持纯关节数组 `[q1, q2, ...]`。

---

## 七、局域网从机发现接口（端口 `14552`）

- **源**：从机 `remote_communicator` 向局域网广播地址（默认 `255.255.255.255:14552`）周期广播
- **目的**：`udp_gateway.py` 监听 `0.0.0.0:14552`
- **数据包格式**：固定 **34 字节** 小端二进制（`<4sBBiHH20s`）

| 偏移 | 类型 | 长度 | 字段 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | `char[4]` | 4 B | `magic` | 固定 `b"RCD1"` |
| 4 | `uint8` | 1 B | `version` | 固定 `1` |
| 5 | `uint8` | 1 B | `type` | 固定 `1`（beacon） |
| 6 | `int32` | 4 B | `arm` | 机械臂型号（`5` 或 `7`） |
| 10 | `uint16` | 2 B | `command_port` | 从机命令端口（默认 `14550`） |
| 12 | `uint16` | 2 B | `feedback_port` | 从机反馈端口（默认 `14551`） |
| 14 | `char[20]` | 20 B | `name` | ASCII 名称，`\x00` 补零（可由 `discoveryName` 过滤） |

- **超时策略**：超过 `discoveryTimeoutSec`（默认 `3.0 s`）未收到新信标则判定离线并停止向 14550 发送控制帧。

---

## 八、Sigma.7 主端通信接口（TCP `6340`）

- **连接方式**：`udp_gateway.py`（TCP 客户端）主动连接 Sigma.7 控制台（TCP 服务端 `127.0.0.1:6340`），开启 `TCP_NODELAY`，断线每 `1.5 s` 自动重连。
- **帧封装格式**：4 位十进制 ASCII 长度头（不足补零，不含长度头自身 4 字节，范围 `1~1024`/`<=9999`）+ 空格分隔 ASCII 文本正文。

### 8.1 位置帧（源：Sigma.7 控制台 → 目的：`udp_gateway.py`）

- **格式**：`<4位长度>x y z alpha beta gamma gripper`（7 个浮点数）
  - `x, y, z`：平移坐标（m）
  - `alpha, beta, gamma`：腕部姿态角（°）
  - `gripper`：夹爪角度（°）
- **示例**：`00660.012300 0.020100 -0.003300 1.200000 -0.400000 29.800000 18.500000`

### 8.2 力控制帧（源：`udp_gateway.py` → 目的：Sigma.7 控制台）

- **格式**：`<4位长度>Fx Fy Fz Tx Ty Tz Fgripper gripper_status`（前 7 个 `%.6f` 浮点数 + 第 8 个十进制整数）
  - `Fx, Fy, Fz`（N）、`Tx, Ty, Tz`（N·m）、`Fgripper`（N）、`gripper_status`（透传从端 `0/1/2`）
- **示例**：`00651.500000 -2.250000 0.000000 0.400000 0.000000 0.000000 0.300000 0`
- **模式行为**：
  - `carte_vel`（mode 4）：输出三维弹性-阻尼虚拟力阱 + 夹爪触觉/状态力。
  - `carte_inc`（mode 5）：关闭虚拟力阱，前 7 维力/力矩全输出 `0.000000`（帧格式不变）。
  - TCP 断开前自动发送一帧全零力。

---

## 九、Omni 主端通信接口（UDP `8002` / `8003`）

### 9.1 位置反馈帧（源：Omni 驱动 → 目的：`udp_gateway.py` 监听 `0.0.0.0:8002`）

- **格式**：固定 **24 字节** 小端二进制（`<4s5f`），无长度头。

| 偏移 | 类型 | 长度 | 字段 | 单位 / 说明 |
| --- | --- | --- | --- | --- |
| 0 | `char[4]` | 4 B | `magic` | 固定 `b"omni"`（`0x6F 6D 6E 69`） |
| 4 | `float32` | 4 B | `X` | m |
| 8 | `float32` | 4 B | `Y` | m |
| 12 | `float32` | 4 B | `Z` | m |
| 16 | `float32` | 4 B | `Roll` | ° |
| 20 | `float32` | 4 B | `Gripper` | ° |

- **校验**：长度必须 ≥ 24、魔数等于 `b"omni"`、5 个值必须有限且绝对值 `<= 1.0e4`；以 `b"force_feedback"` 或 `{` 开头的回环包静默忽略。

### 9.2 力控制帧（源：`udp_gateway.py` → 目的：Omni 驱动 `UDP 8003`）

- **无序启停与断线等待重连**：
  - 网关启动即监听 `0.0.0.0:8002` 并关闭 Windows `SIO_UDP_CONNRESET`，不依赖 Omni 与显控的启动顺序；
  - 未收到 8002 位置包时，`omni_force_loop` 静默等待不发包；
  - 超过 `positionTimeoutSec`（默认 `0.5 s`）未收到位置包判定为 Omni 断开：补发 1 帧全零力后停止发包、清空旧源地址并广播 `omni_status: false`，静默等待 Omni 重新启动发来 8002 报文后自动恢复 8003 力控输出（发送频率 `forceRateHz`，默认 `100 Hz`）。
- **格式**：固定 **42 字节** 小端二进制（`<14sII5f`，无补零对齐）。

| 偏移 | 类型 | 长度 | 字段 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | `char[14]` | 14 B | `magic` | 固定 `b"force_feedback"` |
| 14 | `uint32` | 4 B | `version` | 固定 `1` |
| 18 | `uint32` | 4 B | `sequence` | 局部自增序号（按 $2^{32}$ 回绕） |
| 22 | `float32[5]` | 20 B | `forces_N` | `[fx, fy, fz, fw, fg]`；前 4 维由从端 `wrench`（`fx,fy,fz,mx`）映射，第 5 维由 `gripper_force` 映射；未激活或缺少/超时（>2s）反馈数据时输出 `[0.0, 0.0, 0.0, 0.0, 0.0]` |

---

## 十、外部视频与前端依赖接口

1. **RTSP 视频源**（源：网络相机，如 `rtsp://192.168.1.168:8554/0` → 目的：`video_gateway.py` 调起的 `ffmpeg`）：
   - 通过 `-rtsp_transport udp`（可配 `VIDEO_RTSP_TRANSPORT`）、`-fflags nobuffer+discardcorrupt`、`-flags low_delay` 拉流并转成 MJPEG 输出给 HTTP `/mjpeg`。
2. **USB 本地相机**（无网络通信）：
   - 浏览器通过 `navigator.mediaDevices.getUserMedia` 直接采集本地摄像头，仅在客户端渲染。
3. **自定义视频代理模板（可选）**（源：浏览器 `<video>` → 目的：`http://127.0.0.1:8888/stream?src={encodedUrl}`）：
   - 仅当视频面板“传输”选择“自定义代理模板（`proxy`）”时使用。
4. **Three.js ES 模块 CDN**（源：`https://cdn.jsdelivr.net/npm/three@0.163.0/build/three.module.js` → 目的：浏览器 `src/renderer.js`）：
   - 用于加载 3D 渲染引擎（若部署在完全离线内网环境，建议后续改为本地静态资源）。
