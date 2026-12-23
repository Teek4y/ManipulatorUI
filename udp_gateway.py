# ─── UDP 网关服务 ──────────────────────────────────────────────────────
#
# 本模块实现 WebSocket ↔ UDP 双向桥接网关，用于浏览器端与机器人控制器之间的通信：
# - 命令方向：浏览器 WebSocket（/command） → UDP 数据包 → 机器人控制器
# - 状态方向：机器人控制器 UDP 数据包 → WebSocket 广播 → 浏览器（/state）
#
# 架构（单一 WebSocket 端口，按路径分流）：
#   浏览器 ←ws://host:9000/state──→ 状态通道（只广播反馈）
#   浏览器 ←ws://host:9000/command→ 命令通道（JSON 命令 → 二进制 UDP）
#   udp_gateway ←UDP 14550/14551/14552→ 机器人控制器（命令 / 反馈 / 发现广播）
#   udp_gateway ←TCP 6340→ Sigma.7 控制台（力反馈力阱，双向）
#
# 特性：
# - 纯 Python 实现 WebSocket 协议（RFC 6455），无需第三方依赖
# - 状态与命令共用一个 WebSocket 端口，靠请求路径区分角色
# - 支持二进制和 JSON 两种反馈帧格式
# - 多客户端状态广播
# - 自动重连与错误恢复
# - 环境变量/配置文件双层参数配置

# ─── 标准库导入 ──────────────────────────────────────────────────────

# Base64 编码，用于 WebSocket 握手中的 Sec-WebSocket-Accept 计算
import base64
# 双端队列，用作每个 WebSocket 客户端的出站发送队列
import collections
# SHA-1 哈希，用于 WebSocket 握手中的密钥派生
import hashlib
# JSON 解析与序列化，用于命令帧和反馈帧的编解码
import json
# 操作系统接口，用于文件路径和环境变量读取
import os
# 套接字接口，用于 UDP 通信和 TCP 服务器
import socket
# 二进制数据打包/解包，用于命令帧编码和反馈帧解码
import struct
# 系统相关，用于 stdout 刷新
import sys
# 线程支持，用于并发处理多个 WebSocket 连接和 UDP 收发
import threading
# 时间相关，用于时间戳和延时
import time
# TCP 服务器框架，用于 WebSocket 服务器基础
from socketserver import StreamRequestHandler, TCPServer, ThreadingMixIn


# ─── 常量定义 ────────────────────────────────────────────────────────

# 脚本所在目录的绝对路径，用于定位配置文件
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
# 控制配置文件的路径
CONFIG_PATH = os.path.join(BASE_DIR, "config", "control-config.json")
# WebSocket 协议魔术字符串，用于握手时的 Sec-WebSocket-Accept 计算（RFC 6455）
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

# 协议魔数与控制模式代码（见 protocal.md）
CONTROL_MAGIC = b"ctl"
FEEDBACK_MAGIC = b"sfb"

# 控制模式到数字代码的映射
MODE_CODES = {
    "joint_abs": 1,   # 关节空间绝对位置
    "joint_vel": 2,   # 关节空间速度控制
    "carte_abs": 3,   # 末端空间绝对位置
    "carte_vel": 4,   # 末端空间位置速度
    "carte_inc": 5,   # 末端空间位置增量
    "elbow_vel": 6,   # 肘部空间位置速度（仅7功能）
}

# 旧模式名到新模式名的兼容映射
MODE_ALIASES = {
    "trajectory": "joint_abs",
    "joint": "joint_vel",
    "cartesian": "carte_vel",
    "elbow": "elbow_vel",
}

# 各机械臂类型在不同模式下需要的目标值数量
TARGET_COUNTS = {
    7: {1: 7, 2: 7, 3: 7, 4: 7, 5: 7, 6: 3},
    5: {1: 5, 2: 5, 3: 5, 4: 5, 5: 5},
}

# 各机械臂类型的反馈关节数量（用于二进制反馈帧解码）
FEEDBACK_COUNTS = {5: 5, 7: 7}


def normalize_mode_name(mode):
    """将控制模式名称归一化为协议标准名称"""
    name = str(mode or "").strip().lower()
    return MODE_ALIASES.get(name, name)


# ─── 配置加载 ────────────────────────────────────────────────────────

def load_config():
    """从配置文件加载 JSON 配置，加载失败时返回空字典"""
    try:
        # 以 UTF-8 编码打开配置文件
        with open(CONFIG_PATH, "r", encoding="utf-8") as fp:
            return json.load(fp)
    except (OSError, json.JSONDecodeError):
        # 文件不存在或 JSON 格式错误时返回空字典
        return {}


# 加载配置并缓存
CONFIG = load_config()
# 提取网络配置节
NETWORK = CONFIG.get("network", {})
# 提取 UDP 配置节
UDP_CONFIG = NETWORK.get("udp", {})


def env_int(name, default):
    """从环境变量读取整数值，未设置时使用默认值"""
    value = os.environ.get(name)
    # 环境变量为 None 或空字符串时使用默认值
    if value in (None, ""):
        return int(default)
    return int(value)


def config_int(name, fallback):
    """从 UDP 配置节读取整数值，未设置时使用回退值"""
    value = UDP_CONFIG.get(name, fallback)
    return int(value)


# ─── 网络参数配置（环境变量优先，配置文件次之，默认值兜底）──────────────

# WebSocket 服务器监听地址
HOST = os.environ.get("UDP_GATEWAY_HOST", UDP_CONFIG.get("wsHost", "127.0.0.1"))

# 网关 WebSocket 端口：状态通道与命令通道共用同一个端口，
# 由请求路径区分角色（/state 收反馈广播，/command 发控制命令）。
WS_PORT = env_int(
    "UDP_WS_PORT",
    config_int("wsPort", 9000),
)

# 机器人命令 UDP 目标地址（命令发送到此 IP）
# "auto"/"discovery"（默认）：通过局域网广播报文中学习从机地址；
# "broadcast"：把命令发往局域网广播地址；
# 具体 IPv4：沿用固定 IP 方式。
ROBOT_COMMAND_HOST = os.environ.get(
    "ROBOT_COMMAND_HOST",
    UDP_CONFIG.get("commandHost", "auto"),
)

# 机器人命令 UDP 目标端口（从端 remote_communicator 监听的端口）
ROBOT_COMMAND_PORT = env_int(
    "ROBOT_COMMAND_PORT",
    config_int("commandPort", 14550),
)

# 反馈 UDP 绑定地址（默认 0.0.0.0，同时接收单播和广播反馈）
FEEDBACK_BIND_HOST = os.environ.get(
    "ROBOT_FEEDBACK_BIND_HOST",
    UDP_CONFIG.get("feedbackBindHost", "0.0.0.0"),
)

# 反馈 UDP 监听端口（机器人反馈数据发送到此端口）
FEEDBACK_PORT = env_int(
    "ROBOT_FEEDBACK_PORT",
    config_int("feedbackPort", 14551),
)

# 局域网广播地址（"broadcast" 模式的目标，也是从机发广播报文的地址）
BROADCAST_ADDRESS = os.environ.get(
    "ROBOT_BROADCAST_ADDRESS",
    UDP_CONFIG.get("broadcastAddress", "255.255.255.255"),
)

# 从机广播发现报文监听端口（从机每 discoveryIntervalSec 广播一次）
DISCOVERY_PORT = env_int(
    "ROBOT_DISCOVERY_PORT",
    config_int("discoveryPort", UDP_CONFIG.get("discoveryPort", 14552)),
)

# 发现报文超时时间：超过该时长未收到广播报文则认为从机离线
DISCOVERY_TIMEOUT_SEC = float(
    os.environ.get(
        "ROBOT_DISCOVERY_TIMEOUT_SEC",
        UDP_CONFIG.get("discoveryTimeoutSec", 3.0),
    )
)

# 只接受名字匹配的从机（留空表示接受局域网内任意一台从机）
DISCOVERY_NAME_FILTER = os.environ.get(
    "ROBOT_DISCOVERY_NAME",
    str(UDP_CONFIG.get("discoveryName", "")),
).strip()

# 命令目标策略：discovery / broadcast / fixed
_COMMAND_HOST_RAW = str(ROBOT_COMMAND_HOST).strip().lower()
if _COMMAND_HOST_RAW in {"", "auto", "discovery"}:
    COMMAND_TARGET_MODE = "discovery"
elif _COMMAND_HOST_RAW in {"broadcast", "255.255.255.255"}:
    COMMAND_TARGET_MODE = "broadcast"
else:
    COMMAND_TARGET_MODE = "fixed"

# 局域网发现报文格式（必须与 remote_communicator 节点一致）
DISCOVERY_MAGIC = b"RCD1"
DISCOVERY_VERSION = 1
DISCOVERY_TYPE_BEACON = 1
DISCOVERY_NAME_LENGTH = 20
DISCOVERY_FORMAT = "<4sBBiHH{}s".format(DISCOVERY_NAME_LENGTH)

# UDP 套接字错误后重新打开的延迟时间（秒）
REOPEN_DELAY = float(os.environ.get("UDP_REOPEN_DELAY", UDP_CONFIG.get("reopenDelaySec", 1.5)))

# UDP 接收缓冲区大小（字节）
UDP_BUFFER_SIZE = env_int("UDP_BUFFER_SIZE", UDP_CONFIG.get("bufferSize", 4096))

# 每个 WebSocket 客户端的出站队列长度（满队列丢弃最旧的帧，保证最新状态优先）
WS_WRITE_QUEUE = max(2, env_int("WS_WRITE_QUEUE", UDP_CONFIG.get("writeQueueLen", 16)))

# 单个客户端写阻塞多久后判定为卡死并断开（秒）
WS_WRITE_STALL_SEC = float(os.environ.get("WS_WRITE_STALL_SEC", UDP_CONFIG.get("writeStallSec", 3.0)))

# 状态反馈推送到 WebSocket 的限频（Hz）；0 表示不限频，按接收速率推送
STATE_PUSH_HZ = float(os.environ.get("STATE_PUSH_HZ", UDP_CONFIG.get("statePushHz", 15.0)))

# 上一次状态推送的时间戳（供反馈线程限频使用）
STATE_PUSH_LAST = [0.0]

# ─── Sigma.7 力反馈控制台参数 ────────────────────────────────────────

SIGMA7_CONFIG = NETWORK.get("sigma7", {})
SIGMA7_ENABLED = os.environ.get("SIGMA7_ENABLED", str(SIGMA7_CONFIG.get("enabled", True))).lower() not in {"0", "false", "no"}
SIGMA7_HOST = os.environ.get("SIGMA7_HOST", SIGMA7_CONFIG.get("host", "127.0.0.1"))
SIGMA7_PORT = env_int("SIGMA7_PORT", SIGMA7_CONFIG.get("port", 6340))

SIGMA7_TARGET = tuple(float(value) for value in SIGMA7_CONFIG.get("targetPosition", [0, 0, 0]))
# XYZ 平移力阱：刚度单位 N/m，阻尼单位 N·s/m，合力按 maxForce (N) 限幅。
SIGMA7_STIFFNESS = float(SIGMA7_CONFIG.get("stiffness", 200.0))
SIGMA7_DAMPING = float(SIGMA7_CONFIG.get("damping", 5.0))
SIGMA7_MAX_FORCE = float(SIGMA7_CONFIG.get("maxForce", 20.0))

# 姿态力阱使用度制角度：刚度单位 N·m/deg，阻尼单位 N·m/(deg/s)，限幅单位 N·m。
SIGMA7_TARGET_ALPHA = float(SIGMA7_CONFIG.get("targetAlpha", 0.0))
SIGMA7_ALPHA_STIFFNESS = float(SIGMA7_CONFIG.get("alphaStiffness", 0.0))
SIGMA7_ALPHA_DAMPING = float(SIGMA7_CONFIG.get("alphaDamping", 1))
SIGMA7_MAX_ALPHA_TORQUE = float(SIGMA7_CONFIG.get("maxAlphaTorque", SIGMA7_CONFIG.get("maxTorque", 0.4)))

SIGMA7_TARGET_BETA = float(SIGMA7_CONFIG.get("targetBeta", 0.0))
SIGMA7_BETA_STIFFNESS = float(SIGMA7_CONFIG.get("betaStiffness", 0.00))
SIGMA7_BETA_DAMPING = float(SIGMA7_CONFIG.get("betaDamping", 5))
SIGMA7_MAX_BETA_TORQUE = float(SIGMA7_CONFIG.get("maxBetaTorque", 0.4))

SIGMA7_TARGET_GAMMA = float(SIGMA7_CONFIG.get("targetGamma", 0.0))
# Gamma 容易振荡，降低弹簧刚度、增加阻尼并收紧力矩上限；可由配置覆盖现场调节。
SIGMA7_GAMMA_STIFFNESS = float(SIGMA7_CONFIG.get("gammaStiffness", 0.00))
SIGMA7_GAMMA_DAMPING = float(SIGMA7_CONFIG.get("gammaDamping", 5))
SIGMA7_MAX_GAMMA_TORQUE = float(SIGMA7_CONFIG.get("maxGammaTorque", 0.4))

SIGMA7_GRIPPER_TARGET_DEG = float(SIGMA7_CONFIG.get("gripperTargetDeg", 15.0))
# 夹爪角度以度计算；二次刚度单位为 N/deg^2，阻尼单位为 N/(deg/s)，输出力单位为 N。
SIGMA7_GRIPPER_STIFFNESS = float(SIGMA7_CONFIG.get("gripperStiffness", 0.02))
SIGMA7_GRIPPER_DAMPING = float(SIGMA7_CONFIG.get("gripperDamping", 0.002))
SIGMA7_MAX_GRIPPER_FORCE = float(SIGMA7_CONFIG.get("maxGripperForce", 1.0))
SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED = str(SIGMA7_CONFIG.get("gripperForceFeedbackEnabled", True)).lower() not in {"0", "false", "no"}
# 触觉夹持力 → 夹爪力：夹持力为正值（挤压为正），先做死区扣除再按 A 缩放、B 偏置，
# 单位换算后的结果单位为 N，由 maxGripperForce 限幅。A 的单位是 N/原始读数。
SIGMA7_GRIPPER_FORCE_FEEDBACK_A = float(SIGMA7_CONFIG.get("gripperForceFeedbackA", 0.003))
SIGMA7_GRIPPER_FORCE_FEEDBACK_B = float(SIGMA7_CONFIG.get("gripperForceFeedbackB", 0.0))
# 只在实际“夹紧”侧叠加触觉力反馈：夹爪角小于该门限（夹紧方向）才生效，
# 张开方向一律不加，避免反馈力顶开操作者的手指。可由配置覆盖。
SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_LIMIT_DEG = float(
    SIGMA7_CONFIG.get("gripperForceFeedbackAngleLimitDeg", 15.0)
)
# 触觉原始读数死区（与 tactile_gripper 的 total_z 同单位），扣除后可抑制空载漂移噪声
SIGMA7_GRIPPER_TACTILE_DEADBAND = max(0.0, float(SIGMA7_CONFIG.get("gripperTactileDeadband", 10.0)))
# 触觉力一阶低通时间常数（秒）；tactile_gripper 以较高频率发布，未滤波会有明显抖动
SIGMA7_GRIPPER_TACTILE_FILTER_TAU_SEC = max(0.0, float(SIGMA7_CONFIG.get("gripperTactileFilterTauSec", 0.08)))
# 触觉超时（秒）：超过该时长没收到 feedback 里的 gripper_force 就按 0 处理，避免松手后残留力
SIGMA7_GRIPPER_TACTILE_TIMEOUT_SEC = max(0.0, float(SIGMA7_CONFIG.get("gripperTactileTimeoutSec", 0.5)))
# 触觉力硬上限（N）：真实夹持力的映射值单独限幅，不能让它把夹爪手柄整段推走
# （原来的实现只受 maxGripperForce 约束，1~2 N 的反馈力会把手柄顶出手柄行程）。
SIGMA7_MAX_GRIPPER_TACTILE_FORCE = max(0.0, float(SIGMA7_CONFIG.get("maxGripperTactileForce", 0.3)))
# 触觉力变化速率上限（N/s）：抑制“脉动”，力只能按这个斜率上升/回落
SIGMA7_GRIPPER_TACTILE_SLEW_RATE = max(0.0, float(SIGMA7_CONFIG.get("gripperTactileSlewRateNps", 2.0)))
# gripper_status=1 时的按键模拟参数。夹爪角小于门限时叠加固定阻力，
# 在门限两侧产生可感知的按压/释放边界。
SIGMA7_GRIPPER_BUTTON_EMULATION_ANGLE_DEG = max(
    0.0, float(SIGMA7_CONFIG.get("gripperButtonEmulationAngleDeg", 2.0))
)
SIGMA7_GRIPPER_BUTTON_EMULATION_FORCE = max(
    0.0, float(SIGMA7_CONFIG.get("gripperButtonEmulationForceN", 0.3))
)
# gripper_status=2 表示错误抓取，关闭真实触觉并用固定 1 N 反馈。
SIGMA7_GRIPPER_INCORRECT_GRASP_FORCE = 1.0
# 夹紧侧门限的滞环回差（度）：进入用 gripperForceFeedbackAngleLimitDeg，
# 退出用 limit + 回差，避免手柄在门限附近反复穿越导致力通断跳变（脉动的直接来源）。
# 注意：该值会被自动夹到“张开阈值”以下，保证触觉力不可能把手柄推进张开区、
# 伪造出张开指令（见下方 SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_DEG 的修正）。
SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_DEG = (
    SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_LIMIT_DEG
    + max(0.0, float(SIGMA7_CONFIG.get("gripperForceFeedbackAngleHysteresisDeg", 4.0)))
)
# 张开方向输入死区（度）：手柄在 gripperTargetDeg 以上的行程只有几度，
# 张开侧必须用小平死区（原实现与闭合侧共用 10°，直接导致“张不开”）。
# 判定规则是纯角度：夹爪角越过 gripperTargetDeg + 该值即稳定输出张开信号，
# 不再依赖角度变化率。
SIGMA7_GRIPPER_OPEN_DEAD_ZONE_DEG = max(
    0.0, float(SIGMA7_CONFIG.get("gripperOpenDeadZoneDeg", 2.0))
)
# 触觉力门限的退出角必须落在“张开判定阈值”以下，留 1° 余量：
# 否则反馈力把手柄推过退出角之后，张开判定会被一起触发，形成
# “张开 → 力降 → 手柄回落 → 闭合 → 力升”的自激。配置写大了自动夹回来。
SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_LIMIT_DEG = (
    SIGMA7_GRIPPER_TARGET_DEG + SIGMA7_GRIPPER_OPEN_DEAD_ZONE_DEG - 1.0
)
if SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_DEG > SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_LIMIT_DEG:
    SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_DEG = max(
        SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_LIMIT_DEG,
        SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_LIMIT_DEG,
    )
# 基于夹持力的闭合抑制（原始读数）：达到该力后不再下发闭合指令，
# 回落到 release_ratio 倍以下才恢复；0 表示关闭该功能。
# 这是打断“主端恒速闭合 → 从端反复夹紧/回退 → 力脉动”闭环的关键。
SIGMA7_GRIPPER_CLOSE_FORCE_LIMIT = max(
    0.0, float(SIGMA7_CONFIG.get("gripperCloseForceLimit", 250.0))
)
SIGMA7_GRIPPER_CLOSE_FORCE_RELEASE_RATIO = min(
    1.0, max(0.0, float(SIGMA7_CONFIG.get("gripperCloseForceReleaseRatio", 0.85)))
)
# 触觉力造成的位置偏置补偿上限（度）：反馈力会把手柄顶开，做闭合判断前要把它扣掉。
# 偏置按 appliedForce / gripperStiffness 估算，但必须限幅——偏置一旦超过闭合死区的
# 很大一部分，闭合判断就会被力反馈牵着走，脱手漂移又会变回“机器人自己动”。
SIGMA7_GRIPPER_TACTILE_BIAS_MAX_DEG = max(
    0.0, float(SIGMA7_CONFIG.get("gripperTactileBiasMaxDeg", 4.0))
)
# 夹到底强制闭合（绝对角度，度）：夹爪角 ≤ 该值时**忽略夹持力限抑制**，
# 无论反馈力多大都继续下发闭合指令。理由：夹到底说明操作者已夹满行程，
# 这一路闭合指令的职责是“持续夹住”，限力由从端柔顺控制器（total_z_threshold）
# 自己完成；若主端一感到力就把闭合指令撤掉，等于替从端做限力，
# 夹持会时断时续、物体握不稳。
SIGMA7_GRIPPER_CLOSE_FORCE_BYPASS_ANGLE_DEG = max(
    0.0, float(SIGMA7_CONFIG.get("gripperCloseForceBypassAngleDeg", 3.0))
)
# 强制闭合区的退出回差（度）：角度回升到 bypass + 回差以上才重新受力限约束
SIGMA7_GRIPPER_CLOSE_FORCE_BYPASS_HYSTERESIS_DEG = max(
    0.0, float(SIGMA7_CONFIG.get("gripperCloseForceBypassHysteresisDeg", 1.0))
)
# 张开死区滞环（度）：张开指令按“角度越阈值即稳定输出”判定，
# 退出阈值 = gripperOpenDeadZoneDeg - 该回差，避免角度在阈值附近抖造成指令通断。
SIGMA7_GRIPPER_OPEN_HYSTERESIS_DEG = max(
    0.0, float(SIGMA7_CONFIG.get("gripperOpenDeadZoneHysteresisDeg", 1.0))
)
SIGMA7_GRIPPER_FORCE_FEEDBACK = 0.0
# 最近一次收到触觉夹持力的时间戳（monotonic），0 表示从未收到
SIGMA7_GRIPPER_FORCE_FEEDBACK_AT = 0.0
SIGMA7_GRIPPER_FORCE_FEEDBACK_LOCK = threading.Lock()
# 夹持力反馈状态日志的限频时间戳
SIGMA7_LAST_TACTILE_REPORT_AT = 0.0
# 从端反馈包里的 gripper_status（整数），原样追加在 Sigma.7 力控制指令的末尾
SIGMA7_ROBOT_GRIPPER_STATUS = 0
SIGMA7_ROBOT_GRIPPER_STATUS_LOCK = threading.Lock()
# gripper_status 变化日志的限频时间戳
SIGMA7_LAST_GRIPPER_STATUS_REPORT_AT = 0.0
# gripper_status 状态变化的打印限频（秒），状态抖动时不刷屏
SIGMA7_GRIPPER_STATUS_LOG_INTERVAL_SEC = 1.0
# gripper_status 状态不变时的心跳打印间隔（秒），用于确认解析通路正常
SIGMA7_GRIPPER_STATUS_HEARTBEAT_SEC = 10.0

SIGMA7_CONTROL_ENABLED = os.environ.get("SIGMA7_CONTROL_ENABLED", str(SIGMA7_CONFIG.get("controlEnabled", True))).lower() not in {"0", "false", "no"}

# 死区分成两类，避免“脱手回弹量”和“力阱手感”互相牵制：
#   - 输入死区（*InputDeadZone / *DeadZone）：属于旧的“偏移 → 定速”映射，现在 Sigma.7/Omni
#     都走增量位置映射，这组常量不再参与控制，仅保留配置兼容（下面单独注释说明）。
#     夹爪例外：夹爪仍按相对角度的双向滞环判定，gripperDeadZone / gripperOpenDeadZone
#     系列参数继续生效。
#   - 力反馈死区（*ForceDeadZone / rotationDeadZoneDeg）：力阱在该范围内不出弹簧力，
#     只保留阻尼，用于消除零位附近的残余推力与抖动；取太小时力阱会把脱手的腕部
#     一路推着走，取太大则腕部手感变松，缺省取中等的 4°。
# 单位：位置为米，角度为度；速度单位 m/s、°/s。
SIGMA7_CONTROL_RATE_HZ = max(1.0, float(SIGMA7_CONFIG.get("controlRateHz", 100.0)))
SIGMA7_CONTROL_INTERVAL_SEC = 1.0 / SIGMA7_CONTROL_RATE_HZ

# 平移输入死区（米）；Sigma X 轴因结构不对称历史配置放大 1.5 倍，保持可调
SIGMA7_POSITION_DEAD_ZONE = max(0.0, float(SIGMA7_CONFIG.get("positionDeadZone", 0.02)))
SIGMA7_X_DEAD_ZONE_SCALE = max(0.0, float(SIGMA7_CONFIG.get("xDeadZoneScale", 1.5)))

# 姿态力反馈死区（度）：力阱不出弹簧力的范围
SIGMA7_ROTATION_DEAD_ZONE_DEG = max(0.0, float(SIGMA7_CONFIG.get("rotationDeadZoneDeg", 4.0)))
# 姿态输入死区（度）：Alpha/Beta/Gamma 速度指令死区，须覆盖脱手回弹量（缺省 10°）
SIGMA7_ROTATION_INPUT_DEAD_ZONE_DEG = max(
    SIGMA7_ROTATION_DEAD_ZONE_DEG,
    float(SIGMA7_CONFIG.get("rotationInputDeadZoneDeg", 10.0)),
)
# Alpha(roll) 关节回弹/下坠幅度比 Beta、Gamma 更大，输入死区按 1.5 倍取
SIGMA7_ROLL_INPUT_DEAD_ZONE_DEG = max(
    SIGMA7_ROTATION_INPUT_DEAD_ZONE_DEG,
    float(SIGMA7_CONFIG.get("rollInputDeadZoneDeg", 1.5 * SIGMA7_ROTATION_INPUT_DEAD_ZONE_DEG)),
)

# 夹爪输入死区（度）：松手后手柄回到自然位，偏移可达数度，缺省 10°（原 5° 会被顶出死区）
SIGMA7_GRIPPER_DEAD_ZONE_DEG = max(0.0, float(SIGMA7_CONFIG.get("gripperDeadZoneDeg", 10.0)))
# 夹爪力反馈死区（度）：该范围内夹爪弹簧力为零，避免零位附近持续推力把夹爪推走
SIGMA7_GRIPPER_FORCE_DEAD_ZONE_DEG = max(0.0, float(SIGMA7_CONFIG.get("gripperForceDeadZoneDeg", 4.0)))
SIGMA7_LINEAR_VELOCITY = max(0.0, float(SIGMA7_CONFIG.get("linearVelocityMps", 0.02)))
SIGMA7_ANGULAR_VELOCITY = max(0.0, float(SIGMA7_CONFIG.get("angularVelocityRadps", 0.1)))
SIGMA7_ANGULAR_VELOCITY_FILTER_TAU_SEC = max(0.0, float(SIGMA7_CONFIG.get("angularVelocityFilterTauSec", 0.03)))
SIGMA7_GAMMA_LIMIT_DEG = max(0.0, float(SIGMA7_CONFIG.get("gammaLimitDeg", 30.0)))
SIGMA7_ACTIVE_ROBOT_TYPE = int(CONFIG.get("robotType", 7))
SIGMA7_ACTIVE_CONTROL_MODE = "carte_vel"
SIGMA7_CONNECTED = False
# 以下死区 / 限速参数供 Sigma.7 位置速度映射参考（增量模式下按绝对位移与原始角下发）。
SIGMA7_COMMAND_REPORT_INTERVAL_SEC = 0.1
SIGMA7_LAST_COMMAND_REPORT_AT = 0.0


# ─── 控制默认值与增量/速度映射公共参数 ───────────────────────────────
CONTROL_CONFIG = CONFIG.get("control", {})
DEFAULT_LINEAR_SPEED_MPS = max(0.0, float(CONTROL_CONFIG.get("linearSpeed", 0.02)))
DEFAULT_ANGULAR_SPEED_DEGPS = max(0.0, float(CONTROL_CONFIG.get("angularSpeed", 0.2)))
DEFAULT_JOINT_SPEED_DEGPS = max(0.0, float(CONTROL_CONFIG.get("jointSpeed", 0.2)))

HAPTIC_CONFIG = NETWORK.get("haptic", {})
# 力反馈主端设备（其余来源 keyboard/gamepad 由页面发送控制帧）
HAPTIC_SOURCES = ("sigma7", "omni")
# 主端指令下发频率（Hz）
HAPTIC_COMMAND_HZ = max(1.0, float(HAPTIC_CONFIG.get("commandHz", 50.0)))
HAPTIC_COMMAND_INTERVAL_SEC = 1.0 / HAPTIC_COMMAND_HZ
# 设备坐标推送到输入面板的频率（Hz）
HAPTIC_STATE_HZ = max(1.0, float(HAPTIC_CONFIG.get("stateHz", 20.0)))
HAPTIC_STATE_INTERVAL_SEC = 1.0 / HAPTIC_STATE_HZ
# 设备断流多久后自动松开（秒）：超时立即补发停车帧，避免卡在最后一个指令上
HAPTIC_DEVICE_TIMEOUT_SEC = max(0.05, float(HAPTIC_CONFIG.get("deviceTimeoutSec", 0.5)))
# 主端映射总开关（调试时可关掉，只保留键盘/手柄）
HAPTIC_ENABLED = os.environ.get(
    "HAPTIC_ENABLED", str(HAPTIC_CONFIG.get("enabled", True))
).lower() not in {"0", "false", "no"}

# Sigma.7 增量与速度映射参数
SIGMA7_POSITION_SCALE = float(SIGMA7_CONFIG.get("positionScale", 1.0))
SIGMA7_ROLL_SCALE = float(SIGMA7_CONFIG.get("rollScale", 1.0))
SIGMA7_PITCH_SCALE = float(SIGMA7_CONFIG.get("pitchScale", 1.0))
SIGMA7_YAW_SCALE = float(SIGMA7_CONFIG.get("yawScale", 1.0))
SIGMA7_GRIPPER_SCALE = float(SIGMA7_CONFIG.get("gripperScale", 1.0))
SIGMA7_MAX_STEP_M = max(0.0, float(SIGMA7_CONFIG.get("maxStepM", 0.02)))
SIGMA7_MAX_INC_M = max(0.0, float(SIGMA7_CONFIG.get("maxIncM", 1.0)))
SIGMA7_MAX_ROLL_STEP_DEG = max(0.0, float(SIGMA7_CONFIG.get("maxRollStepDeg", 2.0)))
SIGMA7_POS_VEL_SPAN_M = max(1e-4, float(SIGMA7_CONFIG.get("positionVelSpanM", 0.04)))
SIGMA7_ROT_VEL_SPAN_DEG = max(1e-3, float(SIGMA7_CONFIG.get("rotationVelSpanDeg", 20.0)))

# ─── Omni 通信参数（位置 8002 入；力帧 8003 出）──────────────────────

OMNI_CONFIG = NETWORK.get("omni", {})
OMNI_MAGIC = b"omni"
OMNI_POSITION_SIZE = 24
OMNI_FORCE_MAGIC = b"force_feedback"
OMNI_FORCE_VERSION = 1
OMNI_FORCE_FORMAT = "<14sII5f"
OMNI_FORCE_SIZE = struct.calcsize(OMNI_FORCE_FORMAT)
OMNI_BIND_HOST = os.environ.get("OMNI_BIND_HOST", OMNI_CONFIG.get("host", "0.0.0.0"))
OMNI_POSITION_PORT = env_int("OMNI_POSITION_PORT", OMNI_CONFIG.get("positionPort", 8002))
# 力帧目标主机：auto 表示"按最近一帧位置报文的来源 IP 自动判定"
OMNI_FORCE_HOST = os.environ.get("OMNI_FORCE_HOST", OMNI_CONFIG.get("forceHost", "auto"))


def parse_omni_force_port(value):
    """解析力帧目标端口配置（协议默认 8003）"""
    if value is None:
        return None
    if isinstance(value, str):
        text = value.strip().lower()
        if text in {"", "auto", "source", "dynamic"}:
            return None
        try:
            value = int(text, 10)
        except ValueError:
            return None
    try:
        port = int(value)
    except (TypeError, ValueError):
        return None
    return port if 0 < port < 65536 else None


OMNI_FORCE_PORT_FIXED = parse_omni_force_port(
    os.environ.get("OMNI_FORCE_PORT", OMNI_CONFIG.get("forcePort", 8003))
)
OMNI_FORCE_PORT = OMNI_FORCE_PORT_FIXED or 8003
OMNI_FORCE_RATE_HZ = max(1.0, float(OMNI_CONFIG.get("forceRateHz", 100.0)))
OMNI_FORCE_INTERVAL_SEC = 1.0 / OMNI_FORCE_RATE_HZ
OMNI_POSITION_TIMEOUT_SEC = max(0.05, float(OMNI_CONFIG.get("positionTimeoutSec", 0.5)))
OMNI_POSITION_SCALE = float(OMNI_CONFIG.get("positionScale", 1.0))
OMNI_ROLL_SCALE = float(OMNI_CONFIG.get("rollScale", 1.0))
OMNI_GRIPPER_SCALE = float(OMNI_CONFIG.get("gripperScale", 1.0))
OMNI_MAX_STEP_M = max(0.0, float(OMNI_CONFIG.get("maxStepM", 0.02)))
OMNI_MAX_INC_M = max(0.0, float(OMNI_CONFIG.get("maxIncM", 1.0)))
OMNI_MAX_ROLL_STEP_DEG = max(0.0, float(OMNI_CONFIG.get("maxRollStepDeg", 2.0)))
OMNI_POS_VEL_SPAN_M = max(1e-4, float(OMNI_CONFIG.get("positionVelSpanM", 0.04)))
OMNI_ROT_VEL_SPAN_DEG = max(1e-3, float(OMNI_CONFIG.get("rotationVelSpanDeg", 20.0)))
# 三个平移轴的方向系数：手柄 X/Y 反向、Z 正向，与 Sigma.7 的既有对应关系一致
OMNI_AXIS_SIGNS = (
    float(OMNI_CONFIG.get("signX", -1.0)),
    float(OMNI_CONFIG.get("signY", -1.0)),
    float(OMNI_CONFIG.get("signZ", 1.0)),
)
# 夹爪角度死区（度）：相对零点正向（张开）/ 负向（闭合）超过死区才出 -1/+1
OMNI_GRIPPER_OPEN_DEG = max(0.0, float(OMNI_CONFIG.get("gripperOpenDeg", 4.0)))
OMNI_GRIPPER_CLOSE_DEG = max(0.0, float(OMNI_CONFIG.get("gripperCloseDeg", 6.0)))
OMNI_GRIPPER_NEUTRAL_DEG = max(0.0, float(OMNI_CONFIG.get("gripperNeutralDeg", 2.0)))
# 力反馈：从端 wrench 映射前 4 维 [fx, fy, fz, fw]，gripper_force 映射第 5 维 fg
OMNI_FORCE_GAIN = float(OMNI_CONFIG.get("forceGain", 0.2))
OMNI_WRENCH_FORCE_GAIN = float(OMNI_CONFIG.get("wrenchForceGain", 0.5))
OMNI_WRENCH_TORQUE_GAIN = float(OMNI_CONFIG.get("wrenchTorqueGain", 0.5))
OMNI_FORCE_MAX_N = max(0.0, float(OMNI_CONFIG.get("forceMaxN", 6.0)))
OMNI_FORCE_ENABLED = os.environ.get(
    "OMNI_FORCE_ENABLED", str(OMNI_CONFIG.get("forceEnabled", True))
).lower() not in {"0", "false", "no"}

# 最近一次收到的机械臂反馈关节角与末端力矩（用于 6/4 列轨迹补全夹爪及 Omni 力反馈）
LAST_FEEDBACK_JOINTS = {}
LAST_FEEDBACK_LOCK = threading.Lock()
ROBOT_WRENCH = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
ROBOT_WRENCH_AT = 0.0
ROBOT_WRENCH_LOCK = threading.Lock()

# 最近一次 Omni 位置报文的来源 (IP, 源端口) 与连接状态
OMNI_LAST_SOURCE = None
OMNI_LAST_SOURCE_LOCK = threading.Lock()
OMNI_INVALID_COUNT = 0
OMNI_CONNECTED = False
OMNI_LAST_RX_AT = 0.0
OMNI_CONN_LOCK = threading.Lock()
# 本机 IPv4 地址缓存（10 s 刷新一次），用于区分"同机"与"局域网"
OMNI_LOCAL_ADDRESS_CACHE = {"at": 0.0, "addresses": {"127.0.0.1"}}
# 当前力帧目标（供面板显示/排查）：{"host", "port", "mode"}
OMNI_FORCE_STATUS = {"host": "", "port": 0, "mode": ""}
OMNI_FORCE_STATUS_LOCK = threading.Lock()


def disable_udp_connreset(sock):
    """Windows 上关闭 UDP SIO_UDP_CONNRESET，避免对端未启动或关闭时抛 WSAECONNRESET(10054)"""
    if hasattr(socket, "SIO_UDP_CONNRESET"):
        try:
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        except OSError:
            pass


# ─── 日志函数 ────────────────────────────────────────────────────────

def log(message):
    """输出带前缀的日志消息并立即刷新 stdout"""
    print(f"[udp_gateway] {message}")
    sys.stdout.flush()


# ─── 局域网从机发现（广播报文） ──────────────────────────────────────

def decode_discovery_beacon(data, address_ip):
    """解析从机周期性广播的发现报文

    报文格式（小端）：magic(4s) version(B) type(B) arm(i)
    command_port(H) feedback_port(H) name(20s)

    Args:
        data: 原始 UDP 数据
        address_ip: 报文来源 IP，即从机地址
    Returns:
        解析成功的字典；报文非法或名字过滤不匹配时返回 None
    """
    if len(data) < struct.calcsize(DISCOVERY_FORMAT):
        return None
    magic, version, packet_type, arm, command_port, feedback_port, raw_name = struct.unpack_from(
        DISCOVERY_FORMAT, data, 0
    )
    if magic != DISCOVERY_MAGIC or version != DISCOVERY_VERSION or packet_type != DISCOVERY_TYPE_BEACON:
        return None
    if not 1 <= command_port <= 65535 or not 1 <= feedback_port <= 65535:
        return None
    name = raw_name.split(b"\x00", 1)[0].decode("ascii", "ignore").strip()
    if DISCOVERY_NAME_FILTER and name != DISCOVERY_NAME_FILTER:
        return None
    return {
        "host": address_ip,
        "name": name,
        "arm": arm,
        "command_port": command_port,
        "feedback_port": feedback_port,
    }


class RobotDiscovery:
    """监听从机的广播发现报文，自动学习从机地址与端口"""

    def __init__(self):
        self._lock = threading.Lock()
        self._host = None
        self._command_port = None
        self._feedback_port = None
        self._arm = None
        self._name = ""
        self._last_seen = 0.0
        self._ignored = set()
        self._thread = None
        self._started = False

    def start(self):
        """启动后台发现线程（幂等）"""
        if self._started:
            return
        self._started = True
        self._thread = threading.Thread(target=self._run, name="robot-discovery", daemon=True)
        self._thread.start()

    def _run(self):
        while True:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(("0.0.0.0", DISCOVERY_PORT))
                log(f"robot discovery listening on 0.0.0.0:{DISCOVERY_PORT}")
                while True:
                    data, address = sock.recvfrom(UDP_BUFFER_SIZE)
                    beacon = decode_discovery_beacon(data, address[0])
                    if beacon is None:
                        continue
                    self._remember(beacon)
            except OSError as error:
                log(f"UDP discovery socket error: {error}; retrying in {REOPEN_DELAY:.1f}s")
                time.sleep(REOPEN_DELAY)
            finally:
                if sock:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _remember(self, beacon):
        address = (beacon["host"], beacon["command_port"])
        changed = False
        ignored = None
        with self._lock:
            now = time.monotonic()
            known_address = (self._host, self._command_port)
            paired_alive = (
                self._host is not None
                and now - self._last_seen <= DISCOVERY_TIMEOUT_SEC
            )
            if paired_alive and address != known_address:
                # 已与在线从机配对时忽略其它从机，避免命令目标在两者之间来回切换
                ignored = address
            else:
                changed = address != known_address
                self._host = beacon["host"]
                self._command_port = beacon["command_port"]
                self._feedback_port = beacon["feedback_port"]
                self._arm = beacon["arm"]
                self._name = beacon["name"]
                self._last_seen = now
        if ignored is not None:
            if ignored not in self._ignored:
                self._ignored.add(ignored)
                with self._lock:
                    paired = f"{self._host}:{self._command_port} '{self._name}'"
                log(
                    f"ignoring beacon from {ignored[0]}:{ignored[1]} ('{beacon['name']}'); "
                    f"already paired with {paired} (set discoveryName to choose a specific robot)"
                )
            return
        if changed:
            log(
                f"discovered robot '{beacon['name']}' at {beacon['host']}:{beacon['command_port']} "
                f"(feedback {beacon['host']}:{beacon['feedback_port']}, arm={beacon['arm']})"
            )

    def current_target(self):
        """返回当前有效的从机命令地址；尚未发现或已超时返回 None"""
        with self._lock:
            if self._host is None:
                return None
            if time.monotonic() - self._last_seen > DISCOVERY_TIMEOUT_SEC:
                return None
            return (self._host, self._command_port)

    def describe(self):
        """返回当前发现状态的可读描述（用于日志）"""
        with self._lock:
            if self._host is None:
                return "no robot discovered yet"
            age = time.monotonic() - self._last_seen
            state = "online" if age <= DISCOVERY_TIMEOUT_SEC else f"stale {age:.1f}s"
            return f"'{self._name}' {self._host}:{self._command_port} ({state})"


# 全局从机发现实例
ROBOT_DISCOVERY = RobotDiscovery()

# 反馈来源过滤日志的限频时间戳（单元素列表，供 feedback_loop 更新）
FEEDBACK_FILTER_LOG_AT = [0.0]
# 解码失败日志的限频时间戳与抑制计数（异常包可能是持续性的，避免刷屏拖慢反馈线程）
FEEDBACK_ERROR_LOG_AT = [0.0, 0]
# 反馈包缺少 gripper_status 时的限频诊断
FEEDBACK_GRIPPER_STATUS_MISSING_LOG_AT = [0.0]
# 反馈包布局（包长/关节数/尾部字段）的最近一次记录，布局变化时打印一次
FEEDBACK_LAYOUT_SIGNATURE = [None]


# ─── UDP 命令发送器 ──────────────────────────────────────────────────

class CommandUdpSender:
    """UDP 命令包发送器
    线程安全地将命令帧通过 UDP 发送到机器人控制器，
    支持自动重连和错误恢复。
    目标地址由 COMMAND_TARGET_MODE 决定：
    - fixed：始终发往 ROBOT_COMMAND_HOST:ROBOT_COMMAND_PORT；
    - broadcast：发往局域网广播地址 BROADCAST_ADDRESS:ROBOT_COMMAND_PORT；
    - discovery：发往广播发现报文学习到的从机地址；尚未发现从机时丢弃本次
      命令，避免把控制指令发给同网段的其它设备。
    """

    def __init__(self):
        # 线程锁，保证多线程环境下发送操作的原子性
        self.lock = threading.Lock()
        # UDP 套接字实例（延迟创建）
        self.sock = None
        # 固定模式下的目标地址元组（IP, 端口）
        self.fixed_target = (
            (str(ROBOT_COMMAND_HOST).strip(), ROBOT_COMMAND_PORT)
            if COMMAND_TARGET_MODE == "fixed"
            else None
        )
        # 等待发现从机日志的限频时间戳
        self.wait_log_at = 0.0

    def close(self):
        """关闭 UDP 套接字"""
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                # 忽略关闭错误（套接字可能已关闭）
                pass
        self.sock = None

    def open(self):
        """创建 UDP 套接字（如果尚未创建）"""
        if self.sock is None:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            disable_udp_connreset(self.sock)
            # 广播模式下需要 SO_BROADCAST，固定/单播模式设置该选项无副作用
            try:
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            except OSError as error:
                log(f"unable to enable UDP broadcast: {error}")

    def resolve_target(self):
        """解析本次发送的目标地址；无法确定返回 None"""
        if self.fixed_target is not None:
            return self.fixed_target
        if COMMAND_TARGET_MODE == "broadcast":
            return (BROADCAST_ADDRESS, ROBOT_COMMAND_PORT)
        return ROBOT_DISCOVERY.current_target()

    def describe_target(self):
        """返回目标地址的可读描述（用于日志和前端回显）"""
        target = self.resolve_target()
        if target is not None:
            return f"{target[0]}:{target[1]}"
        return "discovery-pending"

    def send(self, packet):
        """线程安全地发送 UDP 数据包，发送失败时自动重试一次
        Args:
            packet: 要发送的二进制数据
        Returns:
            已发送的字节数；未发现从机且无法确定目标时返回 0
        """
        with self.lock:
            target = self.resolve_target()
            if target is None:
                now = time.monotonic()
                if now - self.wait_log_at >= 5.0:
                    self.wait_log_at = now
                    log(
                        f"no robot discovered on LAN; dropping command until an "
                        f"RCD1 beacon arrives on UDP {DISCOVERY_PORT}"
                    )
                return 0
            # 确保套接字已创建
            self.open()
            try:
                # 尝试发送数据包到目标地址
                return self.sock.sendto(packet, target)
            except OSError as error:
                # 发送失败：关闭并重新创建套接字后重试
                log(f"UDP command socket error: {error}; reopening")
                self.close()
                self.open()
                return self.sock.sendto(packet, target)


# 全局 UDP 命令发送器实例
UDP_SENDER = CommandUdpSender()


# ─── 增量位置映射桥（Sigma.7 / Omni）─────────────────────────────────

class HapticBridge:
    """主端设备（Sigma.7 / Omni）与从端机械臂的双模式映射桥：
    - mode=4 (carte_vel)：末端空间位置速度模式；
      * Sigma.7：采用虚拟力阱自动回零（无需按住空格），扣除输入死区后按比例映射到速度；
      * Omni：无力阱，按住空格标零后将相对位移映射到速度，松开补发全零停车。
    - mode=5 (carte_inc)：末端空间位置增量模式（Sigma.7 / Omni 共用）；
      * 未激活（未按空格）：不下发控制指令，面板显示绝对坐标与绝对角度；
      * 按住空格瞬间：记录绝对位姿零点 (X0, Y0, Z0, alpha0/roll0, beta0, gamma0)；
      * 按住期间：平移 (X_t - X0, Y_t - Y0, Z_t - Z0) 与旋转轴（Sigma.7: alpha/beta/gamma；Omni: roll）均取相对零点的增量经比例映射发送；夹爪仍取绝对角度经比例映射发送；
      * 松开或断流：清零点并补发一帧全零增量停车。
    """

    def __init__(self):
        self.lock = threading.Lock()
        # 当前输入源：keyboard / gamepad / sigma7 / omni
        self.source = "keyboard"
        # 是否处于激活状态（按住空格）
        self.engaged = False
        # 激活瞬间标定的零点：(x, y, z, roll/alpha, beta, gamma, gripper)
        self.zero = None
        # 各设备最近一帧 7 维数据：(x, y, z, roll_or_alpha, beta, gamma, gripper, monotonic 时间戳)
        self.device = {}
        # 从页面同步过来的上下文
        self.robot_type = str(CONFIG.get("robotType", 7))
        self.control_mode = "carte_vel"
        # 急停锁定标志：锁定时阻断 Sigma.7 / Omni 继续下发指令
        self.locked = False
        # 速度参数（可由页面速度栏同步覆盖）
        self.linear_speed = DEFAULT_LINEAR_SPEED_MPS
        self.angular_speed = DEFAULT_ANGULAR_SPEED_DEGPS
        # 速度模式下是否正在输出非零指令（用于从非零切回零时发送一次停车帧）
        self._vel_active = False
        # 夹爪指令的滞环状态（Omni 用；Sigma.7 走力阱里更细的一套）
        self.gripper_latched = 0.0
        # 限频时间戳
        self.last_send_at = 0.0
        self.last_state_at = 0.0
        # 力帧 sequence（uint32 自增）
        self.force_sequence = 0
        # 设备专用的夹爪指令解析器（Sigma.7 注册进来的）
        self.gripper_resolvers = {}
        # 状态序号：每次切换输入源/模式或激活/松手递增，用于前端识别过时状态帧
        self.state_seq = 0

    def get_state_seq(self):
        with self.lock:
            return self.state_seq

    def get_zero(self):
        with self.lock:
            if self.engaged and self.zero is not None:
                return {
                    "x": self.zero[0],
                    "y": self.zero[1],
                    "z": self.zero[2],
                    "alpha": self.zero[3],
                    "beta": self.zero[4],
                    "gamma": self.zero[5],
                    "roll": self.zero[3],
                }
            return None

    def get_control_mode(self):
        with self.lock:
            return self.control_mode

    def set_locked(self, locked):
        with self.lock:
            self.locked = bool(locked)
            if self.locked:
                self._vel_active = False

    def set_tuning(self, linear_speed=None, angular_speed=None):
        with self.lock:
            if linear_speed is not None:
                try:
                    value = float(linear_speed)
                    if is_finite(value) and value >= 0.0:
                        self.linear_speed = value
                except (TypeError, ValueError):
                    pass
            if angular_speed is not None:
                try:
                    value = float(angular_speed)
                    if is_finite(value) and value >= 0.0:
                        self.angular_speed = value
                except (TypeError, ValueError):
                    pass

    # ---- 上下文 ----
    def set_context(self, robot_type=None, mode=None):
        stop_mode = None
        with self.lock:
            if robot_type is not None:
                self.robot_type = str(robot_type)
            if mode is not None:
                normalized = normalize_mode_name(mode)
                if normalized and normalized != self.control_mode:
                    prev_mode = self.control_mode
                    self.control_mode = normalized
                    self.state_seq += 1
                    if self.engaged:
                        stop_mode = prev_mode
                        self.engaged = False
                        self.zero = None
                        self.gripper_latched = 0.0
                    elif self._vel_active and prev_mode == "carte_vel":
                        stop_mode = "carte_vel"
                    self._vel_active = False
                    source = self.source
        if stop_mode is not None and source in HAPTIC_SOURCES:
            self._stop(source, stop_mode)
            self.publish_state(force=True)

    def set_source(self, source, publish=True):
        """切换输入源；从主端设备切走时先松手/停车，避免残留指令"""
        if source not in ("keyboard", "gamepad") + HAPTIC_SOURCES:
            return
        send_vel_stop = False
        with self.lock:
            previous = self.source
            mode = self.control_mode
            vel_active = self._vel_active
        if previous in HAPTIC_SOURCES and previous != source:
            self.disengage("input source changed")
            if vel_active and mode == "carte_vel":
                send_vel_stop = True
        if send_vel_stop:
            self._stop(previous, "carte_vel")
        with self.lock:
            self.source = source
            self._vel_active = False
            self.state_seq += 1
        log(f"input source -> {source}")
        if publish:
            self.publish_state(force=True)

    # ---- 设备数据 ----
    def feed(self, source, x, y, z, roll, beta=0.0, gamma=0.0, gripper=0.0):
        """接收一帧设备绝对位置（Sigma.7 7 维 / Omni 5 维补零）"""
        now = time.monotonic()
        with self.lock:
            self.device[source] = (
                float(x),
                float(y),
                float(z),
                float(roll),
                float(beta),
                float(gamma),
                float(gripper),
                now,
            )
        self.publish_state()
        self._dispatch_haptic(now)

    def device_is_fresh(self, source):
        with self.lock:
            device = self.device.get(source)
        return device is not None and time.monotonic() - device[7] <= HAPTIC_DEVICE_TIMEOUT_SEC

    # ---- 激活 / 松开 ----
    def engage(self):
        """按住空格：记录零点并开始下发（carte_inc 支持 Sigma.7/Omni；carte_vel 支持 Omni）"""
        if not HAPTIC_ENABLED:
            return False, "haptic mapping disabled"
        with self.lock:
            if self.locked:
                return False, "emergency locked"
            source = self.source
            mode = self.control_mode
            if source not in HAPTIC_SOURCES:
                return False, f"input source is {source}"
            if mode == "carte_vel" and source == "sigma7":
                log("Sigma.7 carte_vel uses virtual force trap directly (no space engage required)")
                return False, "Sigma.7 carte_vel uses virtual force trap directly"
            if mode not in ("carte_inc", "carte_vel"):
                log(f"{source} mapping ignored: control mode is {mode}")
                return False, f"control mode {mode} does not use engage"
            device = self.device.get(source)
            if device is None or time.monotonic() - device[7] > HAPTIC_DEVICE_TIMEOUT_SEC:
                log(f"{source} mapping ignored: no fresh position data")
                return False, f"no fresh {source} position data"
            if self.engaged and self.zero is not None:
                return True, ""
            self.zero = device[:7]
            self.engaged = True
            self.state_seq += 1
            zero = self.zero
        log(
            f"{source} {mode} engaged, "
            f"zero=({zero[0]:.4f}, {zero[1]:.4f}, {zero[2]:.4f})m "
            f"rot=({zero[3]:.2f}, {zero[4]:.2f}, {zero[5]:.2f})deg "
            f"gripper={zero[6]:.2f}deg"
        )
        self.publish_state(force=True)
        return True, ""

    def disengage(self, reason=""):
        """松开空格 / 切换设备 / 断流：清零点并补发一帧全零停车"""
        with self.lock:
            if not self.engaged:
                return False
            source = self.source
            mode = self.control_mode
            self.engaged = False
            self.zero = None
            self.gripper_latched = 0.0
            self._vel_active = False
            self.state_seq += 1
        suffix = f" ({reason})" if reason else ""
        log(f"{source} {mode} released{suffix}; stop frame sent")
        stop_mode = mode if mode in ("carte_inc", "carte_vel") else "carte_inc"
        self._stop(source, stop_mode)
        self.publish_state(force=True)
        return True

    def check_timeout(self):
        """看门狗调用：设备断流时自动松手/停车，避免卡在最后一个指令上"""
        send_vel_stop = False
        with self.lock:
            source = self.source
            mode = self.control_mode
            device = self.device.get(source) if source in HAPTIC_SOURCES else None
            timed_out = device is None or time.monotonic() - device[7] > HAPTIC_DEVICE_TIMEOUT_SEC
            if self.engaged and timed_out:
                pass_engage = True
            else:
                pass_engage = False
                if self._vel_active and mode == "carte_vel" and source == "sigma7" and timed_out:
                    self._vel_active = False
                    send_vel_stop = True
        if pass_engage:
            self.disengage("device timeout")
        elif send_vel_stop:
            log("sigma7 carte_vel timed out; stop frame sent")
            self._stop("sigma7", "carte_vel")
            self.publish_state(force=True)

    # ---- 映射与下发 ----
    @staticmethod
    def _mapping(source):
        """返回该设备的比例、限幅与方向系数"""
        if source == "sigma7":
            return {
                "scale": SIGMA7_POSITION_SCALE,
                "roll_scale": SIGMA7_ROLL_SCALE,
                "pitch_scale": SIGMA7_PITCH_SCALE,
                "yaw_scale": SIGMA7_YAW_SCALE,
                "gripper_scale": SIGMA7_GRIPPER_SCALE,
                "max_inc": SIGMA7_MAX_INC_M,
                "pos_vel_span": SIGMA7_POS_VEL_SPAN_M,
                "rot_vel_span": SIGMA7_ROT_VEL_SPAN_DEG,
                "signs": (-1.0, -1.0, 1.0),
                "roll_sign": -1.0,
                "pitch_sign": 1.0,
                "yaw_sign": 1.0,
            }
        return {
            "scale": OMNI_POSITION_SCALE,
            "roll_scale": OMNI_ROLL_SCALE,
            "pitch_scale": 1.0,
            "yaw_scale": 1.0,
            "gripper_scale": OMNI_GRIPPER_SCALE,
            "max_inc": OMNI_MAX_INC_M,
            "pos_vel_span": OMNI_POS_VEL_SPAN_M,
            "rot_vel_span": OMNI_ROT_VEL_SPAN_DEG,
            "signs": OMNI_AXIS_SIGNS,
            "roll_sign": -1.0,
            "pitch_sign": 1.0,
            "yaw_sign": 1.0,
        }

    def _gripper_command(self, source, rel_deg):
        """把相对夹爪角度换算成 -1（张开）/ 0（保持）/ +1（闭合）"""
        resolver = self.gripper_resolvers.get(source)
        if resolver is not None:
            return resolver(rel_deg)
        if rel_deg > OMNI_GRIPPER_OPEN_DEG:
            self.gripper_latched = -1.0
        elif rel_deg < -OMNI_GRIPPER_CLOSE_DEG:
            self.gripper_latched = 1.0
        elif abs(rel_deg) < OMNI_GRIPPER_NEUTRAL_DEG:
            self.gripper_latched = 0.0
        return self.gripper_latched

    @staticmethod
    def _deadzone_ratio(offset, deadzone, span):
        """扣除死区后归一化到 [-1, 1]"""
        if abs(offset) <= deadzone:
            return 0.0
        effective = offset - deadzone if offset > 0 else offset + deadzone
        return clamp(effective / max(span, 1e-6), -1.0, 1.0)

    def _dispatch_haptic(self, now):
        """按当前模式分发主端控制帧（carte_inc / carte_vel）"""
        if not HAPTIC_ENABLED:
            return
        frame = None
        with self.lock:
            if self.locked:
                return
            source = self.source
            mode = self.control_mode
            if source not in HAPTIC_SOURCES:
                return
            if source == "sigma7" and not SIGMA7_CONTROL_ENABLED:
                return
            device = self.device.get(source)
            if device is None or now - device[7] > HAPTIC_DEVICE_TIMEOUT_SEC:
                return
            if now - self.last_send_at < HAPTIC_COMMAND_INTERVAL_SEC:
                return

            arm = 7 if str(self.robot_type) == "7" else 5
            mapping = self._mapping(source)

            if mode == "carte_inc":
                if not self.engaged or self.zero is None:
                    return
                zero = self.zero
                # 平移：取激活键按下后的相对坐标 (X_t - X0, Y_t - Y0, Z_t - Z0) 经 k 比例映射
                limit = mapping["max_inc"]
                dx = (device[0] - zero[0]) * mapping["scale"] * mapping["signs"][0]
                dy = (device[1] - zero[1]) * mapping["scale"] * mapping["signs"][1]
                dz = (device[2] - zero[2]) * mapping["scale"] * mapping["signs"][2]
                if limit > 0:
                    dx = clamp(dx, -limit, limit)
                    dy = clamp(dy, -limit, limit)
                    dz = clamp(dz, -limit, limit)
                # 旋转轴：与平移同理，取激活键按下后的相对角度增量经比例映射发送
                droll = (device[3] - zero[3]) * mapping["roll_scale"] * mapping["roll_sign"]
                if source == "sigma7":
                    dpitch = (device[4] - zero[4]) * mapping["pitch_scale"] * mapping["pitch_sign"]
                    dyaw = (device[5] - zero[5]) * mapping["yaw_scale"] * mapping["yaw_sign"]
                else:
                    dpitch = 0.0
                    dyaw = 0.0
                # 夹爪：取绝对角度经比例映射后发送
                dgripper = device[6] * mapping["gripper_scale"]
                self.last_send_at = now
                inc_dict = {
                    "x": dx,
                    "y": dy,
                    "z": dz,
                    "roll": droll,
                    "gripper": dgripper,
                }
                if arm == 7:
                    inc_dict["pitch"] = dpitch
                    inc_dict["yaw"] = dyaw
                frame = {
                    "type": "haptic_control",
                    "mode": "carte_inc",
                    "robotType": str(arm),
                    "increment": inc_dict,
                }

            elif mode == "carte_vel":
                if source == "sigma7":
                    # Sigma.7 虚拟力阱居中，无需按住空格
                    x_dz = SIGMA7_POSITION_DEAD_ZONE * SIGMA7_X_DEAD_ZONE_SCALE
                    y_dz = SIGMA7_POSITION_DEAD_ZONE
                    z_dz = SIGMA7_POSITION_DEAD_ZONE
                    vx = self._deadzone_ratio(device[0] - SIGMA7_TARGET[0], x_dz, mapping["pos_vel_span"]) * self.linear_speed * mapping["signs"][0]
                    vy = self._deadzone_ratio(device[1] - SIGMA7_TARGET[1], y_dz, mapping["pos_vel_span"]) * self.linear_speed * mapping["signs"][1]
                    vz = self._deadzone_ratio(device[2] - SIGMA7_TARGET[2], z_dz, mapping["pos_vel_span"]) * self.linear_speed * mapping["signs"][2]
                    vroll = self._deadzone_ratio(device[3] - SIGMA7_TARGET_ALPHA, SIGMA7_ROLL_INPUT_DEAD_ZONE_DEG, mapping["rot_vel_span"]) * self.angular_speed * mapping["roll_sign"]
                    vpitch = self._deadzone_ratio(device[4] - SIGMA7_TARGET_BETA, SIGMA7_ROTATION_INPUT_DEAD_ZONE_DEG, mapping["rot_vel_span"]) * self.angular_speed * mapping["pitch_sign"]
                    vyaw = self._deadzone_ratio(device[5] - SIGMA7_TARGET_GAMMA, SIGMA7_ROTATION_INPUT_DEAD_ZONE_DEG, mapping["rot_vel_span"]) * self.angular_speed * mapping["yaw_sign"]
                    vgripper = self._gripper_command("sigma7", device[6] - SIGMA7_GRIPPER_TARGET_DEG)
                else:
                    # Omni 无虚拟力阱，需按住空格标零后产生速度
                    if not self.engaged or self.zero is None:
                        return
                    zero = self.zero
                    vx = self._deadzone_ratio(device[0] - zero[0], SIGMA7_POSITION_DEAD_ZONE, mapping["pos_vel_span"]) * self.linear_speed * mapping["signs"][0]
                    vy = self._deadzone_ratio(device[1] - zero[1], SIGMA7_POSITION_DEAD_ZONE, mapping["pos_vel_span"]) * self.linear_speed * mapping["signs"][1]
                    vz = self._deadzone_ratio(device[2] - zero[2], SIGMA7_POSITION_DEAD_ZONE, mapping["pos_vel_span"]) * self.linear_speed * mapping["signs"][2]
                    vroll = self._deadzone_ratio(device[3] - zero[3], SIGMA7_ROTATION_INPUT_DEAD_ZONE_DEG, mapping["rot_vel_span"]) * self.angular_speed * mapping["roll_sign"]
                    vpitch = 0.0
                    vyaw = 0.0
                    vgripper = self._gripper_command("omni", device[6] - zero[6])

                values_check = (vx, vy, vz, vroll, vpitch, vyaw, vgripper) if arm == 7 else (vx, vy, vz, vroll, vgripper)
                all_zero = all(abs(val) < 1e-9 for val in values_check)
                if all_zero and not self._vel_active:
                    return
                self._vel_active = not all_zero
                self.last_send_at = now
                vel_dict = {
                    "x": vx,
                    "y": vy,
                    "z": vz,
                    "roll": vroll,
                    "gripper": vgripper,
                }
                if arm == 7:
                    vel_dict["pitch"] = vpitch
                    vel_dict["yaw"] = vyaw
                frame = {
                    "type": "haptic_control" if not all_zero else "haptic_stop",
                    "mode": "carte_vel",
                    "robotType": str(arm),
                    "velocity": vel_dict,
                }

        if frame is None:
            return
        packet = encode_command_frame(frame)
        if packet is None:
            return
        sent = UDP_SENDER.send(packet)
        broadcast_sigma7_command(frame, sent)

    def _stop(self, source, mode_name="carte_inc"):
        """松手停车：一帧全零帧"""
        if source not in HAPTIC_SOURCES:
            return
        if mode_name not in ("carte_inc", "carte_vel"):
            mode_name = "carte_inc"
        with self.lock:
            robot_type = self.robot_type
        frame = {
            "type": "haptic_stop",
            "mode": mode_name,
            "robotType": robot_type,
            "velocity": {
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "gripper": 0.0,
            },
        }
        packet = encode_command_frame(frame)
        if packet is None:
            return
        sent = UDP_SENDER.send(packet)
        broadcast_sigma7_command(frame, sent)

    # ---- 力反馈 ----
    def omni_force_vector(self):
        """Omni 力帧的五维力（Fx Fy Fz Fw Fg）

        前 4 维由从端 wrench 映射，第 5 维由 gripper_force 映射。
        缺少数据、未激活或未选 Omni 时输出全零。
        """
        if not (OMNI_FORCE_ENABLED and self.engaged):
            return (0.0, 0.0, 0.0, 0.0, 0.0)
        with self.lock:
            if self.source != "omni":
                return (0.0, 0.0, 0.0, 0.0, 0.0)
        now = time.monotonic()
        fx = fy = fz = fw = fg = 0.0
        with ROBOT_WRENCH_LOCK:
            wrench = ROBOT_WRENCH
            wrench_at = ROBOT_WRENCH_AT
        if wrench_at > 0 and now - wrench_at <= 2.0:
            fx = clamp(OMNI_WRENCH_FORCE_GAIN * wrench[0], -OMNI_FORCE_MAX_N, OMNI_FORCE_MAX_N)
            fy = clamp(OMNI_WRENCH_FORCE_GAIN * wrench[1], -OMNI_FORCE_MAX_N, OMNI_FORCE_MAX_N)
            fz = clamp(OMNI_WRENCH_FORCE_GAIN * wrench[2], -OMNI_FORCE_MAX_N, OMNI_FORCE_MAX_N)
            fw = clamp(OMNI_WRENCH_TORQUE_GAIN * wrench[3], -OMNI_FORCE_MAX_N, OMNI_FORCE_MAX_N)
        with SIGMA7_GRIPPER_FORCE_FEEDBACK_LOCK:
            measured = SIGMA7_GRIPPER_FORCE_FEEDBACK
            measured_at = SIGMA7_GRIPPER_FORCE_FEEDBACK_AT
        if measured_at > 0 and now - measured_at <= 2.0:
            fg = clamp(OMNI_FORCE_GAIN * abs(measured), 0.0, OMNI_FORCE_MAX_N)
        return (fx, fy, fz, fw, fg)

    def next_force_sequence(self):
        """力帧 sequence：uint32 自增，用于“哪一帧最新”的局部时间戳判断"""
        with self.lock:
            self.force_sequence = (self.force_sequence + 1) & 0xFFFFFFFF
            return self.force_sequence

    # ---- 面板显示 ----
    @staticmethod
    def _build_device_snapshot(device, zero, use_relative, now):
        connected = device is not None and now - device[7] <= HAPTIC_DEVICE_TIMEOUT_SEC
        abs_vals = device[:7] if device is not None else (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        if device is not None and zero is not None and use_relative:
            relative = tuple(device[index] - zero[index] for index in range(6))
        else:
            relative = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        return {
            "connected": connected,
            "absolute": {
                "x": abs_vals[0],
                "y": abs_vals[1],
                "z": abs_vals[2],
                "alpha": abs_vals[3],
                "beta": abs_vals[4],
                "gamma": abs_vals[5],
                "roll": abs_vals[3],
                "gripper": abs_vals[6],
            },
            "relative": {
                "x": relative[0],
                "y": relative[1],
                "z": relative[2],
                "alpha": relative[3],
                "beta": relative[4],
                "gamma": relative[5],
                "roll": relative[3],
            },
        }

    def publish_state(self, force=False):
        """把设备连接状态、绝对坐标与相对位置推给状态通道（限频）"""
        now = time.monotonic()
        if not force and now - self.last_state_at < HAPTIC_STATE_INTERVAL_SEC:
            return
        self.last_state_at = now
        with self.lock:
            source = self.source
            mode = self.control_mode
            engaged = self.engaged
            zero = self.zero
            state_seq = self.state_seq
            devices = {
                name: self._build_device_snapshot(
                    self.device.get(name),
                    zero,
                    engaged and source == name,
                    now,
                )
                for name in HAPTIC_SOURCES
            }
            active = (
                devices[source]
                if source in devices
                else self._build_device_snapshot(None, None, False, now)
            )
        broadcast_state({
            "type": "haptic_state",
            "source": source,
            "mode": mode,
            "haptic": source in HAPTIC_SOURCES,
            "connected": active["connected"],
            "engaged": engaged,
            "stateSeq": state_seq,
            "zero": (
                {
                    "x": zero[0],
                    "y": zero[1],
                    "z": zero[2],
                    "alpha": zero[3],
                    "beta": zero[4],
                    "gamma": zero[5],
                    "roll": zero[3],
                }
                if (engaged and zero is not None and source in HAPTIC_SOURCES)
                else None
            ),
            "absolute": active["absolute"],
            "relative": active["relative"],
            "devices": devices,
            "roll": active["absolute"]["roll"],
            "gripper": active["absolute"]["gripper"],
            "forceTarget": self._force_target_text(),
        })

    @staticmethod
    def _force_target_text():
        """力帧当前发往哪里（"127.0.0.1:8003 (loopback)"），未确定时为空串"""
        with OMNI_FORCE_STATUS_LOCK:
            host = OMNI_FORCE_STATUS["host"]
            port = OMNI_FORCE_STATUS["port"]
            mode = OMNI_FORCE_STATUS["mode"]
        if not host:
            return ""
        return f"{host}:{port} ({mode})"


# 全局增量映射实例
HAPTIC = HapticBridge()


class Sigma7ForceTrap:
    def __init__(self):
        self.target = (SIGMA7_HOST, SIGMA7_PORT)
        self.filtered_angular_velocities = None
        # 触觉夹持力的一阶低通状态（原始读数，已扣死区）
        self.filtered_gripper_tactile = 0.0
        # 真正送进力阱的触觉力（N，经限幅与斜率限制）
        self.applied_gripper_tactile = 0.0
        # 当前帧叠加在夹爪基础力阱上的总附加反馈力（真实触觉、按键模拟或固定力）。
        self.applied_gripper_extra_force = 0.0
        # 夹紧侧门限的滞环状态
        self.gripper_tactile_gate = False
        # 基于夹持力的闭合抑制状态（滞环）
        self.gripper_close_blocked = False
        # 张开指令的滞环状态（角度越阈值后稳定保持）
        self.gripper_open_latched = False
        # 夹到底强制闭合的滞环状态（该状态下忽略夹持力限）
        self.gripper_close_force_bypass = False

    def run(self):
        while True:
            sock = None
            try:
                sock = socket.create_connection(self.target, timeout=2.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(2.0)
                log(f"Sigma.7 connected to {self.target[0]}:{self.target[1]}")
                self.filtered_angular_velocities = None
                self.filtered_gripper_tactile = 0.0
                self.applied_gripper_tactile = 0.0
                self.applied_gripper_extra_force = 0.0
                self.gripper_tactile_gate = False
                self.gripper_close_blocked = False
                self.gripper_open_latched = False
                self.gripper_close_force_bypass = False
                previous_values = None
                previous_at = None
                while True:
                    values = self.receive_values(sock)
                    set_sigma7_connected(True)
                    now = time.monotonic()
                    forces = self.compute_forces(values, previous_values, previous_at, now)
                    self.send_forces(sock, forces)
                    previous_values = values[:7]
                    previous_at = now
                    # 增量/速度映射：把 7 维绝对位置交给触觉桥
                    HAPTIC.feed("sigma7", values[0], values[1], values[2], values[3], values[4], values[5], values[6])
            except (OSError, ValueError) as error:
                log(f"Sigma.7 connection error: {error}; retrying in {REOPEN_DELAY:.1f}s")
                time.sleep(REOPEN_DELAY)
            finally:
                if sock:
                    try:
                        self.send_forces(sock, (0.0,) * 7)
                    except OSError:
                        pass
                    sock.close()
                set_sigma7_connected(False)

    @staticmethod
    def receive_values(sock):
        header = receive_exact(sock, 4)
        try:
            size = int(header.decode("ascii"))
        except ValueError as error:
            raise ValueError("Sigma.7 frame header is invalid") from error
        if not 0 < size <= 1024:
            raise ValueError(f"Sigma.7 frame size is invalid: {size}")
        values = tuple(float(value) for value in receive_exact(sock, size).decode("ascii").split())
        if len(values) != 7:
            raise ValueError(f"Sigma.7 position frame requires 7 values, got {len(values)}")
        return values

    # 计算Sigma.7机械臂的力和力矩，根据当前位置、上一次位置及时间间隔计算速度和角速度，并应用弹性-阻尼模型限制力和力矩。
    def compute_forces(self, values, previous_values, previous_at, now):
        global SIGMA7_LAST_TACTILE_REPORT_AT
        if HAPTIC.get_control_mode() == "carte_inc":
            self.filtered_gripper_tactile = 0.0
            self.applied_gripper_tactile = 0.0
            self.applied_gripper_extra_force = 0.0
            self.gripper_tactile_gate = False
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        position = values[:3]
        velocity = (0.0, 0.0, 0.0)
        angular_velocities = (0.0, 0.0, 0.0, 0.0)
        elapsed = 0.0
        if previous_values is not None and previous_at is not None:
            elapsed = now - previous_at
            if elapsed > 0:
                velocity = tuple(
                    (position[index] - previous_values[index]) / elapsed 
                    for index in range(3)
                )
                angular_velocities = tuple(
                    (values[index + 3] - previous_values[index + 3]) / elapsed
                    for index in range(4)
                )
        if self.filtered_angular_velocities is None:
            self.filtered_angular_velocities = angular_velocities
        elif elapsed > 0:
            filter_alpha = (
                elapsed / (SIGMA7_ANGULAR_VELOCITY_FILTER_TAU_SEC + elapsed)
                if SIGMA7_ANGULAR_VELOCITY_FILTER_TAU_SEC > 0
                else 1.0
            )
            self.filtered_angular_velocities = tuple(
                previous + filter_alpha * (current - previous)
                for previous, current in zip(self.filtered_angular_velocities, angular_velocities)
            )
        angular_velocities = self.filtered_angular_velocities
        forces = tuple(
            -SIGMA7_STIFFNESS * (position[index] - SIGMA7_TARGET[index]) - SIGMA7_DAMPING * velocity[index]
            for index in range(3)
        )
        magnitude = sum(value * value for value in forces) ** 0.5
        if magnitude > SIGMA7_MAX_FORCE:
            scale = SIGMA7_MAX_FORCE / magnitude
            forces = tuple(value * scale for value in forces)
        targets = (SIGMA7_TARGET_ALPHA, SIGMA7_TARGET_BETA, SIGMA7_TARGET_GAMMA)
        stiffnesses = (SIGMA7_ALPHA_STIFFNESS, SIGMA7_BETA_STIFFNESS, SIGMA7_GAMMA_STIFFNESS)
        dampings = (SIGMA7_ALPHA_DAMPING, SIGMA7_BETA_DAMPING, SIGMA7_GAMMA_DAMPING)
        torque_limits = (SIGMA7_MAX_ALPHA_TORQUE, SIGMA7_MAX_BETA_TORQUE, SIGMA7_MAX_GAMMA_TORQUE)
        # Force Dimension 的输出顺序为 Tx, Ty, Tz，对应 Alpha、Beta、Gamma。
        torques = tuple(
            0.0 if abs(values[index + 3] - targets[index]) <= SIGMA7_ROTATION_DEAD_ZONE_DEG else clamp(
                -stiffnesses[index] * (
                    values[index + 3] - targets[index]
                    - (0.5 * SIGMA7_ROTATION_DEAD_ZONE_DEG if values[index + 3] > targets[index] else -0.5 * SIGMA7_ROTATION_DEAD_ZONE_DEG)
                )
                - dampings[index] * angular_velocities[index],
                -torque_limits[index],
                torque_limits[index],
            )
            for index in range(3)
        )
        gripper_error = values[6] - SIGMA7_GRIPPER_TARGET_DEG
        # 力反馈死区：夹爪落在零位附近时不出弹簧力，否则松手后的一点偏移就会被
        # 力阱持续推着走（夹爪自己张开/闭合），并把它推出输入死区产生意外速度指令。
        if abs(gripper_error) <= SIGMA7_GRIPPER_FORCE_DEAD_ZONE_DEG:
            gripper_spring_force = 0.0
        else:
            gripper_spring_force = -SIGMA7_GRIPPER_STIFFNESS * (
                gripper_error
                - (0.5 * SIGMA7_GRIPPER_FORCE_DEAD_ZONE_DEG if gripper_error > 0 else -0.5 * SIGMA7_GRIPPER_FORCE_DEAD_ZONE_DEG)
            )
        gripper_force = clamp(
            gripper_spring_force - SIGMA7_GRIPPER_DAMPING * angular_velocities[3],
            0,
            SIGMA7_MAX_GRIPPER_FORCE,
        )
        # ── 夹持力（触觉）反馈：叠加在夹爪力阱的“夹紧”单侧 ──────────────
        # 从端 remote_communicator 把 /tactile_gripper/response_total/both 的
        # total_z（-total_z 为正的挤压）追加在 UDP 反馈包尾。
        # 稳定性处理（抓取后“脉动”的三个来源逐个掐掉）：
        #   1) 硬限幅 maxGripperTactileForce：反馈力不得大到把夹爪手柄推出手柄行程；
        #   2) 斜率限制 gripperTactileSlewRateNps：力只能斜坡上升/回落，不出阶跃；
        #   3) 门限滞环：进入 < angleLimit、退出 > angleLimit + 回差，
        #      手柄在门限附近抖动时力不会反复通断（原来的硬切换就是脉动源）。
        with SIGMA7_ROBOT_GRIPPER_STATUS_LOCK:
            gripper_status = SIGMA7_ROBOT_GRIPPER_STATUS
        tactile_force = 0.0
        if (
            SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED
            and gripper_status != 2
        ):
            with SIGMA7_GRIPPER_FORCE_FEEDBACK_LOCK:
                measured_force = SIGMA7_GRIPPER_FORCE_FEEDBACK
                measured_at = SIGMA7_GRIPPER_FORCE_FEEDBACK_AT
            force_fresh = SIGMA7_GRIPPER_TACTILE_TIMEOUT_SEC <= 0 or (
                measured_at > 0
                and now - measured_at <= SIGMA7_GRIPPER_TACTILE_TIMEOUT_SEC
            )
            if force_fresh:
                # 死区扣除：抑制空载时的零点漂移，只把真实挤压量送进力阱
                raw_force = max(0.0, abs(measured_force) - SIGMA7_GRIPPER_TACTILE_DEADBAND)
                # 一阶低通：触觉发布频率高、原始读数抖，直接叠加会让夹爪发颤
                tau = SIGMA7_GRIPPER_TACTILE_FILTER_TAU_SEC
                if tau <= 0 or elapsed <= 0:
                    self.filtered_gripper_tactile = raw_force
                else:
                    alpha = elapsed / (tau + elapsed)
                    self.filtered_gripper_tactile += alpha * (
                        raw_force - self.filtered_gripper_tactile
                    )
                # 目标力：A/B 映射后单独限幅（不再受 maxGripperForce 的宽限）
                target_tactile = clamp(
                    SIGMA7_GRIPPER_FORCE_FEEDBACK_A * self.filtered_gripper_tactile
                    + SIGMA7_GRIPPER_FORCE_FEEDBACK_B,
                    -SIGMA7_MAX_GRIPPER_TACTILE_FORCE,
                    SIGMA7_MAX_GRIPPER_TACTILE_FORCE,
                )
                # 夹紧侧门限（带滞环）：只在“正在夹紧”的角度区间施加
                if self.gripper_tactile_gate:
                    if values[6] > SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_EXIT_DEG:
                        self.gripper_tactile_gate = False
                elif values[6] < SIGMA7_GRIPPER_FORCE_FEEDBACK_ANGLE_LIMIT_DEG:
                    self.gripper_tactile_gate = True
                applied_target = target_tactile if self.gripper_tactile_gate else 0.0
                # 斜率限制：力按 N/s 斜坡逼近目标，抑制脉动
                if SIGMA7_GRIPPER_TACTILE_SLEW_RATE > 0 and elapsed > 0:
                    max_step = SIGMA7_GRIPPER_TACTILE_SLEW_RATE * elapsed
                    delta = applied_target - self.applied_gripper_tactile
                    if delta > max_step:
                        delta = max_step
                    elif delta < -max_step:
                        delta = -max_step
                    self.applied_gripper_tactile += delta
                else:
                    self.applied_gripper_tactile = applied_target
                tactile_force = max(0.0, self.applied_gripper_tactile)
                gripper_force = clamp(
                    gripper_force + tactile_force, 0, SIGMA7_MAX_GRIPPER_FORCE
                )
            else:
                # 触觉超时（从端断流/节点未起）时清零，避免残留夹持力锁死手柄
                self.filtered_gripper_tactile = 0.0
                self.applied_gripper_tactile = 0.0
                self.gripper_tactile_gate = False
        if SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED and tactile_force > 0.0:
            if now - SIGMA7_LAST_TACTILE_REPORT_AT >= 2.0:
                SIGMA7_LAST_TACTILE_REPORT_AT = now
                log(
                    "Sigma.7 gripper tactile "
                    f"raw={measured_force:.1f} filtered={self.filtered_gripper_tactile:.1f} "
                    f"force(N)={tactile_force:.2f} gate={'closing' if self.gripper_tactile_gate else 'open-side'} "
                    f"angle(deg)={values[6]:.1f}"
                )
        # 状态 1：保留真实触觉力，并在夹爪小于 2° 时模拟按键的按下阻力。
        if (
            gripper_status == 1
            and values[6] < SIGMA7_GRIPPER_BUTTON_EMULATION_ANGLE_DEG
        ):
            button_force = SIGMA7_GRIPPER_BUTTON_EMULATION_FORCE
        else:
            button_force = 0.0
        # 状态 2：真实夹持力失效，改用固定 1 N 的错误抓取反馈。
        if gripper_status == 2:
            self.filtered_gripper_tactile = 0.0
            self.applied_gripper_tactile = 0.0
            gripper_force = clamp(
                gripper_force + SIGMA7_GRIPPER_INCORRECT_GRASP_FORCE,
                0,
                SIGMA7_MAX_GRIPPER_FORCE,
            )
            self.applied_gripper_extra_force = SIGMA7_GRIPPER_INCORRECT_GRASP_FORCE
        else:
            gripper_force = clamp(
                gripper_force + button_force,
                0,
                SIGMA7_MAX_GRIPPER_FORCE,
            )
            self.applied_gripper_extra_force = tactile_force + button_force
        # torques = tuple([0.4, 0.0, 0.0])
        return (*forces, *torques, gripper_force)

    @staticmethod
    def send_forces(sock, forces):
        """发送 Sigma.7 力控制指令。

        帧格式（ASCII，长度前缀 + 空格分隔）：
            `len` + Fx Fy Fz Tx Ty Tz gripper_force + gripper_status

        前 7 个字段是力阱算出的浮点量（N / Nm），第 8 个字段是**整数**
        （从端反馈包里的 gripper_status，原样透传，不带小数点），
        供 Sigma.7 侧按夹爪状态做额外的触觉/指示处理。
        """
        with SIGMA7_ROBOT_GRIPPER_STATUS_LOCK:
            gripper_status = SIGMA7_ROBOT_GRIPPER_STATUS
        tokens = [f"{value:.6f}" for value in forces]
        tokens.append(f"{int(gripper_status):d}")
        body = " ".join(tokens).encode("ascii")
        if len(body) > 9999:
            raise ValueError("Sigma.7 force frame is too large")
        sock.sendall(f"{len(body):04d}".encode("ascii") + body)

    def _gripper_close_blocked(self):
        """基于夹持力的闭合抑制（带滞环）：力到位后不再继续闭合。

        主端以恒定速度闭合时，从端柔顺控制器会在阈值附近“夹紧—回退”循环，
        夹持力跟着锯齿波动，操作者感到的是脉动力。力到位即停闭合可以从源头
        打断这个循环；力回落到 release_ratio 倍以下后恢复闭合。
        """
        if (
            SIGMA7_GRIPPER_CLOSE_FORCE_LIMIT <= 0.0
            or not SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED
        ):
            self.gripper_close_blocked = False
            return False
        with SIGMA7_ROBOT_GRIPPER_STATUS_LOCK:
            gripper_status = SIGMA7_ROBOT_GRIPPER_STATUS
        if gripper_status == 2:
            # 错误抓取时真实触觉已被固定 1 N 反馈取代，不应再参与力限抑制。
            self.gripper_close_blocked = False
            return False
        with SIGMA7_GRIPPER_FORCE_FEEDBACK_LOCK:
            measured_force = SIGMA7_GRIPPER_FORCE_FEEDBACK
            measured_at = SIGMA7_GRIPPER_FORCE_FEEDBACK_AT
        if SIGMA7_GRIPPER_TACTILE_TIMEOUT_SEC > 0 and (
            measured_at <= 0
            or time.monotonic() - measured_at > SIGMA7_GRIPPER_TACTILE_TIMEOUT_SEC
        ):
            # 没有可信的力就不抑制，否则断流时夹爪会永远闭不上
            self.gripper_close_blocked = False
            return False
        force = abs(measured_force)
        if self.gripper_close_blocked:
            if force <= SIGMA7_GRIPPER_CLOSE_FORCE_LIMIT * SIGMA7_GRIPPER_CLOSE_FORCE_RELEASE_RATIO:
                self.gripper_close_blocked = False
        elif force >= SIGMA7_GRIPPER_CLOSE_FORCE_LIMIT:
            self.gripper_close_blocked = True
        return self.gripper_close_blocked

    def _gripper_velocity(self, gripper_offset_deg, raw_offset_deg=None):
        """夹爪速度指令：+1.0 闭合 / -1.0 张开 / 0.0 静止（沿用原符号约定）。

        张开侧是**纯角度判定**：夹爪角越过 gripperTargetDeg + gripperOpenDeadZoneDeg
        就稳定输出 -1（不再看角度变化率），回落到 openDeadZone - 回差 以下才撤销，
        滞环避免阈值附近指令通断。手柄在 gripperTargetDeg 以上的行程只有几度，
        所以张开死区必须小；若释放后的自然位本身就在张开侧，把 gripperTargetDeg
        上调到该自然位，而不是把张开死区放大。

        闭合侧用**扣掉触觉力位移后**的偏移：操作者按住手柄时力反馈会把它顶开
        几度，不扣的话会误判成“松手了”（偏置已限幅），闭合还受
        gripperCloseForceLimit 的力限抑制；但夹爪角一旦进入
        gripperCloseForceBypassAngleDeg 以内（夹到底），就不再施加力限抑制，
        无论反馈力多大都保持闭合输出。
        """
        if raw_offset_deg is None:
            raw_offset_deg = gripper_offset_deg
        # “夹到底”用原始角度判断：这是手柄的真实位置，与力反馈偏置无关。
        gripper_angle_deg = SIGMA7_GRIPPER_TARGET_DEG + raw_offset_deg
        # 夹到底后强制闭合（带滞环），忽略力限
        if self.gripper_close_force_bypass:
            if gripper_angle_deg > (
                SIGMA7_GRIPPER_CLOSE_FORCE_BYPASS_ANGLE_DEG
                + SIGMA7_GRIPPER_CLOSE_FORCE_BYPASS_HYSTERESIS_DEG
            ):
                self.gripper_close_force_bypass = False
        elif gripper_angle_deg <= SIGMA7_GRIPPER_CLOSE_FORCE_BYPASS_ANGLE_DEG:
            self.gripper_close_force_bypass = True
        # 张开判定（带滞环，纯角度）
        open_exit_deg = max(
            0.0, SIGMA7_GRIPPER_OPEN_DEAD_ZONE_DEG - SIGMA7_GRIPPER_OPEN_HYSTERESIS_DEG
        )
        if raw_offset_deg > SIGMA7_GRIPPER_OPEN_DEAD_ZONE_DEG:
            self.gripper_open_latched = True
        elif raw_offset_deg <= open_exit_deg:
            self.gripper_open_latched = False
        if self.gripper_open_latched:
            return -1.0
        # 闭合判定：夹到底 → 强制闭合；否则受夹持力限抑制
        if gripper_offset_deg < -SIGMA7_GRIPPER_DEAD_ZONE_DEG:
            if self.gripper_close_force_bypass:
                return 1.0
            return 0.0 if self._gripper_close_blocked() else 1.0
        return 0.0

    def gripper_command(self, relative_deg):
        """增量映射下的夹爪速度：相对零点的夹爪角 → -1 张开 / 0 保持 / +1 闭合。

        沿用原来那套夹爪判定（张开侧小平死区 + 滞环、闭合侧大死区 + 夹持力限抑制
        + 夹到底的几何硬卡口），只是把“相对固定零位”换成“相对空格按下瞬间的零点”。
        触觉力会把手柄顶开几度，这里先把 F/Kp 的偏移扣掉再判定，
        否则反馈力本身会伪造出“松手/张开”。
        """
        bias_deg = 0.0
        if SIGMA7_GRIPPER_STIFFNESS > 1e-9:
            bias_deg = min(
                SIGMA7_GRIPPER_TACTILE_BIAS_MAX_DEG,
                self.applied_gripper_extra_force / SIGMA7_GRIPPER_STIFFNESS,
            )
        return self._gripper_velocity(relative_deg - bias_deg, relative_deg)


def receive_exact(sock, size):
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("Sigma.7 console disconnected")
        data.extend(chunk)
    return bytes(data)


def clamp(value, minimum, maximum):
    return min(maximum, max(minimum, value))


SIGMA7_TRAP = Sigma7ForceTrap()
# Sigma.7 的夹爪指令继续由力阱里那套判定给出（带触觉偏置补偿、力限抑制与滞环）
HAPTIC.gripper_resolvers["sigma7"] = SIGMA7_TRAP.gripper_command
# 状态 WebSocket 客户端集合（用于广播反馈数据）
STATE_CLIENTS = set()
# 状态客户端集合的线程锁
STATE_CLIENTS_LOCK = threading.Lock()


def set_sigma7_connected(connected):
    global SIGMA7_CONNECTED
    connected = bool(connected)
    if connected == SIGMA7_CONNECTED:
        return
    SIGMA7_CONNECTED = connected
    broadcast_state({"type": "sigma7_status", "connected": connected})


def update_sigma7_robot_type(frame):
    global SIGMA7_ACTIVE_ROBOT_TYPE
    try:
        robot_type = int(frame.get("robotType") or frame.get("arm"))
    except (TypeError, ValueError):
        return
    if robot_type in TARGET_COUNTS:
        SIGMA7_ACTIVE_ROBOT_TYPE = robot_type
        HAPTIC.set_context(robot_type=robot_type)


def update_sigma7_control_mode(frame):
    global SIGMA7_ACTIVE_CONTROL_MODE
    mode = normalize_mode_name(frame.get("mode"))
    if mode in MODE_CODES:
        SIGMA7_ACTIVE_CONTROL_MODE = mode
        HAPTIC.set_context(mode=mode)


def broadcast_sigma7_command(frame, sent):
    global SIGMA7_LAST_COMMAND_REPORT_AT
    now = time.monotonic()
    if now - SIGMA7_LAST_COMMAND_REPORT_AT < SIGMA7_COMMAND_REPORT_INTERVAL_SEC:
        return
    SIGMA7_LAST_COMMAND_REPORT_AT = now
    broadcast_state({
        "type": "sigma7_command",
        "frame": frame,
        "bytes": sent,
        "udpTarget": UDP_SENDER.describe_target(),
    })


# ─── Omni 输入：8002 位置帧接收 / 8002 力帧发送 ─────────────────────

def decode_omni_position(data):
    """解析 Omni 位置报文

    报文格式（小端，24 字节）：
        char[4] magic   b"omni"（0x6F 6D 6E 69）
        float32 X (m)
        float32 Y (m)
        float32 Z (m)
        float32 Roll (°)
        float32 Gripper (°)

    Returns:
        (x, y, z, roll, gripper) 元组；magic 不匹配、长度不足或数值非法时返回 None
    """
    if len(data) < OMNI_POSITION_SIZE or data[:4] != OMNI_MAGIC:
        return None
    x, y, z, roll, gripper = struct.unpack_from("<5f", data, 4)
    values = (x, y, z, roll, gripper)
    for value in values:
        if not is_finite(value) or abs(value) > 1.0e4:
            return None
    return values


def encode_omni_force_frame(forces, sequence, version=OMNI_FORCE_VERSION):
    """将 Omni 5 维力控指令打包为 42 字节小端二进制帧：
    <14sII5f> = b"force_feedback"(14B) + version(uint32) + sequence(uint32) + [fx, fy, fz, fw, fg](5*float32)
    """
    safe_forces = []
    for index in range(5):
        value = float(forces[index]) if index < len(forces) else 0.0
        safe_forces.append(value if is_finite(value) else 0.0)
    return struct.pack(
        OMNI_FORCE_FORMAT,
        OMNI_FORCE_MAGIC,
        int(version) & 0xFFFFFFFF,
        int(sequence) & 0xFFFFFFFF,
        *safe_forces,
    )


def set_omni_connected(connected, peer=""):
    """更新 Omni 在线状态；状态变化时打日志、清/记源地址并广播给前端"""
    global OMNI_CONNECTED, OMNI_LAST_SOURCE
    connected = bool(connected)
    changed = False
    with OMNI_CONN_LOCK:
        if connected != OMNI_CONNECTED:
            OMNI_CONNECTED = connected
            changed = True
    if not changed:
        return
    if connected:
        log(f"Omni connected from {peer}" if peer else "Omni connected")
    else:
        log(f"Omni disconnected; waiting for reconnect on UDP {OMNI_BIND_HOST}:{OMNI_POSITION_PORT}")
        if str(OMNI_FORCE_HOST).strip().lower() in {"auto", "discovery", ""}:
            with OMNI_LAST_SOURCE_LOCK:
                OMNI_LAST_SOURCE = None
            with OMNI_FORCE_STATUS_LOCK:
                OMNI_FORCE_STATUS.update({"host": "", "port": 0, "mode": "waiting"})
    broadcast_state({"type": "omni_status", "connected": connected})
    HAPTIC.publish_state(force=True)


def omni_input_loop():
    """监听 positionPort（缺省 8002）的 Omni 位置报文，转给增量/速度映射桥（支持任意先后启停与断线重连）"""
    global OMNI_INVALID_COUNT, OMNI_LAST_SOURCE, OMNI_LAST_RX_AT
    sock = None
    failures = 0
    while True:
        try:
            if sock is None:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                disable_udp_connreset(sock)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind((OMNI_BIND_HOST, OMNI_POSITION_PORT))
                failures = 0
                log(f"Omni position listener on UDP {OMNI_BIND_HOST}:{OMNI_POSITION_PORT}")
            data, address = sock.recvfrom(2048)
            # 忽略同机回环的力控制帧（二进制 force_feedback 或历史 JSON）
            if data.startswith(OMNI_FORCE_MAGIC) or data[:1] == b"{":
                continue
            values = decode_omni_position(data)
            if values is None:
                OMNI_INVALID_COUNT += 1
                if OMNI_INVALID_COUNT in (1, 10, 100) or OMNI_INVALID_COUNT % 500 == 0:
                    log(
                        f"invalid Omni packet from {address[0]}:{address[1]} ({len(data)} bytes), "
                        f"invalid_feedback={OMNI_INVALID_COUNT}"
                    )
                continue
            with OMNI_LAST_SOURCE_LOCK:
                OMNI_LAST_SOURCE = (address[0], address[1])
            with OMNI_CONN_LOCK:
                OMNI_LAST_RX_AT = time.monotonic()
            set_omni_connected(True, f"{address[0]}:{address[1]}")
            try:
                HAPTIC.feed("omni", values[0], values[1], values[2], values[3], 0.0, 0.0, values[4])
            except Exception as error:  # noqa: BLE001
                # 单帧处理异常不应打断接收线程
                log(f"Omni frame handling error: {error}")
        except OSError as error:
            failures += 1
            # 端口被占用时会每 1.5 s 重试一次，日志只在头几次和每 10 次打一行
            if failures <= 2 or failures % 10 == 0:
                log(
                    f"Omni position listener error: {error}; retrying in {REOPEN_DELAY:.1f}s "
                    f"(attempt {failures})"
                )
                if failures == 1:
                    log(
                        f"hint: UDP {OMNI_BIND_HOST}:{OMNI_POSITION_PORT} is held by another process. "
                        "When the Omni driver runs on this same host, bind the driver to another "
                        "port (e.g. 8003) and keep sending positions here; this UI then replies "
                        "force frames to the driver's source port automatically."
                    )
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
                sock = None
            time.sleep(REOPEN_DELAY)


def local_ip_addresses():
    """本机 IPv4 地址集合（缓存 10 s）

    同机与局域网的唯一区别就是"位置报文的来源 IP 是不是本机地址"，
    所以这里要把所有可能的本机地址都收进来：回环、主机名解析结果、
    默认路由出口地址（主机名解析不全时靠它兜底）。
    """
    now = time.monotonic()
    if now - OMNI_LOCAL_ADDRESS_CACHE["at"] < 10.0:
        return OMNI_LOCAL_ADDRESS_CACHE["addresses"]

    addresses = {"127.0.0.1"}
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            addresses.add(info[4][0])
    except OSError:
        pass
    # UDP connect 不会真的发包，只用来问系统"走默认路由时源地址是谁"
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 53))
        addresses.add(probe.getsockname()[0])
    except OSError:
        pass
    finally:
        probe.close()

    OMNI_LOCAL_ADDRESS_CACHE["at"] = now
    OMNI_LOCAL_ADDRESS_CACHE["addresses"] = addresses
    return addresses


def resolve_omni_force_target():
    """决定力帧发往哪个 (host, port, mode)

    覆盖三种部署：

    1. **驱动与显控同机**（来源 IP 是本机地址）：显控占着 positionPort（8002）收位置，
       驱动只能用另一个端口（固定如 8003，或系统分配的临时端口）发位置帧。因此力帧
       回给"该报文自己的源端口"，不需要额外配置；驱动只发不收时也不会报错。
    2. **驱动在局域网另一台机器**：回给来源 IP 的协议端口（forcePort，缺省 8002）。
       不能用源端口——很多驱动用临时端口发位置、另开 8002 收力帧。
    3. **显式固定**：forceHost / OMNI_FORCE_HOST 填了 IP，就发到该 IP:forcePort。

    Returns:
        (host, port, mode)；mode="waiting" 表示还没有位置报文；
        None 表示同机且驱动也占用同一个端口，无法区分，只能提示改端口。
    """
    configured_host = str(OMNI_FORCE_HOST).strip()
    with OMNI_LAST_SOURCE_LOCK:
        source = OMNI_LAST_SOURCE

    # 3) 显式配置优先
    if configured_host.lower() not in {"auto", "discovery", ""}:
        return (configured_host, OMNI_FORCE_PORT_FIXED or 8003, "configured")

    if source is None:
        return ("", 0, "waiting")

    source_ip, _source_port = source
    local = source_ip in local_ip_addresses()
    target_port = OMNI_FORCE_PORT_FIXED or 8003
    return (source_ip, target_port, "loopback" if local else "lan")


def omni_force_loop():
    """按固定频率向 Omni 驱动发送 42 字节二进制力控制帧（UDP 8003，支持任意先后启停与断线重连）

    二进制帧格式（小端，42 字节，<14sII5f）：
        b"force_feedback" (14B) + version (uint32=1) + sequence (uint32) + [Fx,Fy,Fz,Fw,Fg] (5*float32)

    - 不依赖启动顺序：Omni 未启动或关闭超时后静默等待，不再持续发包或刷报错；
    - 断线瞬间补发一帧全零力，防止残留力锁定手柄；
    - Omni 重新启动并向 8002 发送位置帧后自动恢复 8003 力控输出。
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    disable_udp_connreset(sock)
    last_target = None
    last_error_log_at = 0.0
    while True:
        try:
            with OMNI_CONN_LOCK:
                rx_at = OMNI_LAST_RX_AT
                was_connected = OMNI_CONNECTED
            now = time.monotonic()
            fresh = rx_at > 0.0 and (now - rx_at <= OMNI_POSITION_TIMEOUT_SEC)

            if not fresh:
                if was_connected:
                    if last_target is not None:
                        try:
                            zero_pkt = encode_omni_force_frame((0.0, 0.0, 0.0, 0.0, 0.0), HAPTIC.next_force_sequence())
                            sock.sendto(zero_pkt, last_target)
                        except OSError:
                            pass
                    last_target = None
                    set_omni_connected(False)
                time.sleep(0.1)
                continue

            target = resolve_omni_force_target()
            if target is None:
                time.sleep(0.1)
                continue

            host, port, mode = target
            if mode == "waiting":
                time.sleep(0.1)
                continue

            if (host, port) != last_target:
                last_target = (host, port)
                with OMNI_FORCE_STATUS_LOCK:
                    OMNI_FORCE_STATUS.update({"host": host, "port": port, "mode": mode})
                log(f"Omni force target -> {host}:{port} ({mode})")

            forces = HAPTIC.omni_force_vector()
            payload = encode_omni_force_frame(forces, HAPTIC.next_force_sequence())
            sock.sendto(payload, (host, port))
        except OSError as error:
            now = time.monotonic()
            if now - last_error_log_at >= 2.0:
                last_error_log_at = now
                log(f"Omni force sender error: {error}")
            time.sleep(0.2)
        time.sleep(OMNI_FORCE_INTERVAL_SEC)


def haptic_watchdog():
    """巡检增量映射：设备断流时自动松手，避免卡在最后一个增量上"""
    while True:
        time.sleep(0.1)
        try:
            HAPTIC.check_timeout()
        except Exception as error:  # noqa: BLE001
            log(f"haptic watchdog error: {error}")


# ─── WebSocket 服务器 ────────────────────────────────────────────────

# 所有已建立 WebSocket 连接的客户端（状态通道 + 命令通道），供卡死看门狗巡检
WS_CLIENTS = set()
WS_CLIENTS_LOCK = threading.Lock()


def ws_write_watchdog():
    """巡检各客户端写线程，把写阻塞过久的连接断开

    写阻塞说明对端已经不读数据（浏览器标签页卡住、休眠、网络半断等）。
    断开后浏览器会自动重连，状态通道恢复，而广播线程全程不受影响。
    """
    while True:
        time.sleep(0.5)
        with WS_CLIENTS_LOCK:
            clients = list(WS_CLIENTS)
        for client in clients:
            blocked = client.write_blocked_for()
            if blocked > WS_WRITE_STALL_SEC:
                log(
                    f"dropping stalled websocket {client.role} client {client.peer()} "
                    f"after {blocked:.1f}s blocked write"
                )
                client.force_close()


class ThreadedTcpServer(ThreadingMixIn, TCPServer):
    """多线程 TCP 服务器
    每个客户端连接在独立线程中处理，支持并发连接。
    """
    # 允许地址重用（避免 TIME_WAIT 状态导致端口占用）
    allow_reuse_address = True
    # 守护线程模式，主线程退出时自动终止
    daemon_threads = True


class WebSocketHandler(StreamRequestHandler):
    """WebSocket 连接处理器基类
    实现 WebSocket 协议握手、帧读写、心跳响应等基础功能。
    子类需重写 on_open / on_close / on_text 方法实现业务逻辑。
    """

    # 角色标识（子类覆盖），用于日志输出
    role = "websocket"

    def setup(self):
        """初始化连接：配置 TCP 选项并启动该客户端专属的发送线程"""
        super().setup()
        # 出站队列：满队列时丢弃最旧的帧，保证慢客户端只会丢旧状态，不会阻塞发送方
        self._outbox = collections.deque(maxlen=WS_WRITE_QUEUE)
        self._outbox_cond = threading.Condition()
        self._writer_stop = False
        # 当前阻塞写在本次写调用开始的时间戳（0 表示未在写），供看门狗检测卡死
        self._write_started_at = 0.0
        self._closed = False
        # 握手请求路径（如 /state、/command），用于在同一端口上区分通道角色
        self.request_path = "/"
        try:
            # 禁用 Nagle 算法，减少小包延迟（WebSocket 需要低延迟）
            self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            # 某些平台可能不支持此选项，忽略错误
            pass
        # 每个客户端一条独立发送线程：一个客户端卡住只影响它自己
        self._writer = threading.Thread(
            target=self._write_loop, name=f"ws-writer-{id(self)}", daemon=True
        )
        self._writer.start()
        with WS_CLIENTS_LOCK:
            WS_CLIENTS.add(self)

    def peer(self):
        """返回对端地址文本，用于日志"""
        return "{}:{}".format(self.client_address[0], self.client_address[1])

    def _write_loop(self):
        """该客户端专属的出站发送循环

        只有本线程会调用 sendall，因此某个客户端接收不过来时阻塞的是它自己的
        发送线程，广播线程（UDP 反馈线程）永远不会被拖住。
        """
        while True:
            with self._outbox_cond:
                while not self._outbox and not self._writer_stop:
                    self._outbox_cond.wait(0.5)
                if not self._outbox:
                    # 只有 writer_stop 置位且队列已排空才会走到这里
                    return
                payload, opcode = self._outbox.popleft()
            self._write_started_at = time.monotonic()
            try:
                write_ws_frame(self.request, payload, opcode)
            except (OSError, ValueError):
                # 客户端已断开，标记停止并让读循环退出
                self._writer_stop = True
                self._close_socket()
                return
            finally:
                self._write_started_at = 0.0

    def _close_socket(self):
        """关闭底层套接字，用于唤醒阻塞中的读写"""
        try:
            self.request.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.request.close()
        except OSError:
            pass

    def force_close(self):
        """看门狗调用：断开写阻塞过久的客户端"""
        self._writer_stop = True
        with self._outbox_cond:
            self._outbox.clear()
            self._outbox_cond.notify_all()
        self._close_socket()

    def write_blocked_for(self):
        """返回当前写已阻塞的秒数，未在写时返回 0"""
        started = self._write_started_at
        return 0.0 if not started else time.monotonic() - started

    def handle(self):
        """处理 WebSocket 连接生命周期"""
        # 执行 WebSocket 握手，失败则直接返回
        if not self.handshake():
            self._release()
            return
        try:
            # 握手成功后先按请求路径确定该连接的角色（状态 / 命令）
            self.resolve_role()
            # 触发 on_open 回调
            self.on_open()
            # 主消息循环：持续读取 WebSocket 帧
            while True:
                # 读取一帧，返回操作码和负载
                opcode, payload = read_ws_frame(self.rfile)
                # 操作码 0x8 = 连接关闭帧
                if opcode == 0x8:
                    break
                # 操作码 0x9 = Ping 帧，自动回复 Pong（操作码 0xA）
                if opcode == 0x9:
                    self.send_frame(payload, opcode=0xA)
                    continue
                # 操作码 0x1 = 文本帧，解码为字符串后交给 on_text 处理
                if opcode == 0x1:
                    self.on_text(payload.decode("utf-8", errors="replace"))
        except (ConnectionError, OSError, ValueError, struct.error):
            # 连接异常时静默退出（客户端断开、套接字被看门狗关闭等）
            pass
        finally:
            # 无论是否异常，都触发 on_close 回调并注销自身
            try:
                self.on_close()
            finally:
                self._release()

    def handshake(self):
        """执行 WebSocket 握手（RFC 6455）
        解析 HTTP Upgrade 请求，计算 Sec-WebSocket-Accept 并返回 101 响应。
        Returns:
            True 握手成功，False 握手失败
        """
        # 读取 HTTP 请求行（如 "GET /state HTTP/1.1"）
        request_line = self.rfile.readline(65536).decode("latin-1", errors="replace").strip()
        # 检查是否为 GET 请求（WebSocket 升级必须以 GET 开始）
        if not request_line.startswith("GET "):
            return False

        # 记录请求路径：同一端口靠路径区分状态通道（/state）与命令通道（/command）
        parts = request_line.split()
        self.request_path = parts[1] if len(parts) >= 2 else "/"
        if not self.request_path.startswith("/"):
            self.request_path = "/" + self.request_path

        # 解析 HTTP 头部
        headers = {}
        while True:
            # 逐行读取头部
            line = self.rfile.readline(65536)
            # 空行表示头部结束
            if line in (b"\r\n", b"\n", b""):
                break
            # 解码行为 Latin-1（HTTP 头部兼容编码）
            text = line.decode("latin-1", errors="replace")
            # 解析键值对
            if ":" in text:
                key, value = text.split(":", 1)
                # 头部名称转小写存储，便于查找
                headers[key.strip().lower()] = value.strip()

        # 获取 Sec-WebSocket-Key 头部（客户端握手必需）
        key = headers.get("sec-websocket-key")
        if not key:
            return False

        # 计算 Sec-WebSocket-Accept：
        # SHA-1(client_key + GUID) 的 Base64 编码
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")

        # 构建 HTTP 101 Switching Protocols 响应
        response = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n"
            "\r\n"
        )
        # 发送握手响应
        self.wfile.write(response.encode("ascii"))
        self.wfile.flush()
        return True

    def on_open(self):
        """连接建立回调，记录客户端地址"""
        log(f"{self.role} client connected from {self.client_address[0]}:{self.client_address[1]}")

    def on_close(self):
        """连接关闭回调，记录断开事件"""
        log(f"{self.role} client disconnected")

    def resolve_role(self):
        """按握手路径确定连接角色（基类不区分，由子类覆盖）"""
        return

    def on_text(self, text):
        """收到文本消息回调，基类为空实现（子类覆盖）"""
        del text  # 基类不处理文本消息

    def send_json(self, payload):
        """发送 JSON 消息（自动序列化为紧凑 JSON 字符串）"""
        self.send_text(json.dumps(payload, ensure_ascii=False, separators=(",", ":")))

    def send_text(self, text):
        """发送文本帧（操作码 0x1）"""
        self.send_frame(text.encode("utf-8"), opcode=0x1)

    def send_frame(self, payload, opcode=0x1):
        """把帧放入本客户端的出站队列（不阻塞调用方）

        队列满时丢弃最旧的帧，因此慢客户端只会落后几帧，不会拖住状态广播；
        真正的套接字写入由本客户端自己的写线程完成。
        """
        with self._outbox_cond:
            if self._writer_stop or self._closed:
                return
            self._outbox.append((payload, opcode))
            self._outbox_cond.notify()

    def _release(self):
        """连接结束时停掉写线程并注销自身"""
        self._closed = True
        self._writer_stop = True
        with self._outbox_cond:
            self._outbox.clear()
            self._outbox_cond.notify_all()
        with WS_CLIENTS_LOCK:
            WS_CLIENTS.discard(self)

    def finish(self):
        """连接收尾：确保被注册到看门狗列表里的实例不会残留"""
        try:
            super().finish()
        except (OSError, ValueError):
            pass
        finally:
            self._release()


# ─── 统一 WebSocket 处理器（单端口，按路径分流）──────────────────────

class GatewayWsHandler(WebSocketHandler):
    """状态通道与命令通道合并后的 WebSocket 处理器

    两者原本跑在两个端口（9001 / 9002），协议和握手完全一致，只有业务不同，
    因此合并成一个监听端口，用请求路径区分角色：
    - /state   ：状态通道，连接后注册进广播集合，只接收反馈帧与 sigma7 消息；
    - /command ：命令通道，接收 JSON 命令帧并编码为二进制 UDP 下发机器人；
    - 其它路径 ：按状态通道处理（兼容不带路径的旧版前端），并打一条日志。
    """

    # 默认角色，resolve_role 会按路径改写
    role = "state"

    def resolve_role(self):
        """按握手路径切换角色"""
        path = (self.request_path or "/").split("?", 1)[0].rstrip("/").lower()
        if path in ("/command", "/cmd"):
            self.role = "command"
        elif path in ("", "/state"):
            self.role = "state"
        else:
            self.role = "state"
            log(f"unknown websocket path {self.request_path!r}; using state channel")

    def on_open(self):
        """连接建立：命令通道回 UDP 目标地址，状态通道注册进广播集合并回监听地址"""
        super().on_open()
        if self.role == "command":
            self.send_json({
                "type": "gateway",       # 消息类型：网关信息
                "role": "command",       # 角色：命令通道
                "udpTarget": UDP_SENDER.describe_target(),  # UDP 目标地址
            })
            return
        with STATE_CLIENTS_LOCK:
            STATE_CLIENTS.add(self)
        self.send_json({
            "type": "gateway",       # 消息类型：网关信息
            "role": "state",         # 角色：状态通道
            "udpListen": f"{FEEDBACK_BIND_HOST}:{FEEDBACK_PORT}",  # UDP 监听地址
            "sigma7Connected": SIGMA7_CONNECTED,
            "omniConnected": OMNI_CONNECTED,
            "inputSource": HAPTIC.source,
        })

    def on_close(self):
        """连接关闭：状态通道需要从广播集合中注销"""
        if self.role == "state":
            with STATE_CLIENTS_LOCK:
                STATE_CLIENTS.discard(self)
        else:
            # 命令通道断开意味着页面不再能松手（空格 keyup 收不到）：
            # 这里主动松手并补一帧停车，避免设备继续按旧零点推指令
            HAPTIC.disengage("command channel closed")
        super().on_close()

    def on_text(self, text):
        """按角色分发文本消息：状态通道只认 ping，命令通道处理控制帧"""
        if self.role == "state":
            if text.strip().lower() == "ping":
                self.send_json({"type": "pong", "timestamp": int(time.time() * 1000)})
            return
        self.handle_command_text(text)

    def handle_command_text(self, text):
        """解析 JSON 命令帧 → 编码为二进制 UDP 包 → 发送到机器人 → 返回发送结果"""
        try:
            frame = json.loads(text)
            if frame.get("type") == "input_source":
                update_sigma7_robot_type(frame)
                update_sigma7_control_mode(frame)
                if "locked" in frame:
                    HAPTIC.set_locked(bool(frame.get("locked")))
                # 输入源互斥：切到 sigma7/omni 时，键盘与手柄指令在页面侧就停了
                HAPTIC.set_source(frame.get("source"))
                self.send_json({"ok": True, "type": "input_source", "source": HAPTIC.source})
                return
            if frame.get("type") == "haptic_engage":
                req_source = frame.get("source")
                if req_source in HAPTIC_SOURCES and req_source != HAPTIC.source:
                    HAPTIC.set_source(req_source, publish=False)
                update_sigma7_robot_type(frame)
                update_sigma7_control_mode(frame)
                if "locked" in frame:
                    HAPTIC.set_locked(bool(frame.get("locked")))
                # 空格按下 → 记录零点并开始下发；松开 → 清零点并补一帧停车
                reason = ""
                if frame.get("engaged"):
                    _ok, reason = HAPTIC.engage()
                else:
                    HAPTIC.disengage("space released")
                self.send_json({
                    "ok": True,
                    "type": "haptic_engage",
                    "engaged": HAPTIC.engaged,
                    "reason": reason,
                    "stateSeq": HAPTIC.get_state_seq(),
                    "zero": HAPTIC.get_zero(),
                })
                return
            if frame.get("type") == "tuning":
                HAPTIC.set_tuning(
                    linear_speed=frame.get("linearSpeed"),
                    angular_speed=frame.get("angularSpeed"),
                )
                self.send_json({"ok": True, "type": "tuning"})
                return
            if frame.get("type") == "estop":
                HAPTIC.set_locked(True)
                HAPTIC.disengage("estop")
                packet = encode_command_frame(frame)
                sent = UDP_SENDER.send(packet) if packet is not None else 0
                self.send_json({
                    "ok": True,
                    "type": "udp_command",
                    "bytes": sent,
                    "udpTarget": UDP_SENDER.describe_target(),
                })
                return
            if frame.get("type") == "estop_release":
                HAPTIC.set_locked(False)
                self.send_json({"ok": True, "type": "estop_release"})
                return
            update_sigma7_robot_type(frame)
            update_sigma7_control_mode(frame)
            # 主端设备接管时，页面发来的末端速度/增量控制帧一律丢弃（保证任一时刻只有一个输入源）
            normalized_mode = normalize_mode_name(frame.get("mode"))
            if (
                HAPTIC.source in HAPTIC_SOURCES
                and frame.get("type") == "control"
                and normalized_mode in ("carte_vel", "carte_inc")
            ):
                self.send_json({"ok": True, "ignored": f"{HAPTIC.source} haptic mapping is active"})
                return
            # 将命令帧编码为二进制 UDP 包
            packet = encode_command_frame(frame)
            # 如果返回 None（如 mode 类型帧），发送忽略确认
            if packet is None:
                self.send_json({"ok": True, "ignored": True})
                return
            # 通过 UDP 发送二进制命令包到机器人
            sent = UDP_SENDER.send(packet)
            self.send_json({
                "ok": True,             # 操作成功
                "type": "udp_command",  # 消息类型
                "bytes": sent,          # 已发送字节数
                "udpTarget": UDP_SENDER.describe_target(),  # UDP 目标地址
            })
        except Exception as error:
            # 命令处理异常时返回错误信息
            self.send_json({"ok": False, "error": str(error)})


# ─── WebSocket 帧读写函数 ────────────────────────────────────────────

def read_ws_frame(rfile):
    """从流中读取一个 WebSocket 帧（RFC 6455）
    Args:
        rfile: 输入流对象
    Returns:
        (opcode, payload) 元组：操作码和负载数据
    """
    # 读取帧头前 2 字节
    header = read_exact(rfile, 2)
    # 第 1 字节：FIN 位 + RSV 位 + 操作码
    first = header[0]
    # 第 2 字节：MASK 位 + 负载长度
    second = header[1]
    # 提取操作码（低 4 位）
    opcode = first & 0x0F
    # 提取负载长度（低 7 位）
    length = second & 0x7F
    # 检查是否掩码（客户端帧必须掩码）
    masked = bool(second & 0x80)

    # 扩展长度处理
    if length == 126:
        # 126 表示后续 2 字节为实际长度（16 位无符号）
        length = struct.unpack("!H", read_exact(rfile, 2))[0]
    elif length == 127:
        # 127 表示后续 8 字节为实际长度（64 位无符号）
        length = struct.unpack("!Q", read_exact(rfile, 8))[0]

    # 如果帧被掩码，读取 4 字节掩码密钥
    mask = read_exact(rfile, 4) if masked else b""
    # 读取负载数据
    payload = read_exact(rfile, length)

    # 如果帧被掩码，执行异或解码
    if masked:
        payload = bytes(byte ^ mask[index % 4] for index, byte in enumerate(payload))

    return opcode, payload


def read_exact(rfile, size):
    """从流中精确读取指定字节数
    Args:
        rfile: 输入流对象
        size: 要读取的字节数
    Returns:
        读取的字节数据
    Raises:
        ConnectionError: 读取字节数不足时抛出
    """
    data = rfile.read(size)
    # 检查是否读取到足够的字节
    if len(data) != size:
        raise ConnectionError("websocket closed")
    return data


def write_ws_frame(sock, payload, opcode=0x1):
    """向套接字写入一个 WebSocket 帧（RFC 6455，服务端帧不掩码）
    Args:
        sock: 套接字对象
        payload: 负载数据（字节串）
        opcode: 操作码（默认 0x1 文本帧）
    """
    length = len(payload)
    # 第 1 字节：FIN=1 + 操作码
    first = 0x80 | (opcode & 0x0F)

    # 根据负载长度选择编码方式
    if length < 126:
        # 短帧：长度直接编码在第二字节
        header = struct.pack("!BB", first, length)
    elif length <= 0xFFFF:
        # 中等帧：126 + 2 字节长度
        header = struct.pack("!BBH", first, 126, length)
    else:
        # 长帧：127 + 8 字节长度
        header = struct.pack("!BBQ", first, 127, length)

    # 发送帧头 + 负载（服务端帧不掩码）
    sock.sendall(header + payload)


# ─── 命令帧编码 ──────────────────────────────────────────────────────

def encode_command_frame(frame):
    """将 JSON 命令帧编码为二进制 UDP 包
    二进制格式：<magic:3s 'ctl'><arm:int32><mode:int32><target0:float32>...<targetN:float32>
    Args:
        frame: JSON 命令对象（字典）
    Returns:
        编码后的二进制数据，或 None（如果帧应被忽略）
    Raises:
        ValueError: 帧格式无效时抛出
    """
    # 帧必须是字典类型
    if not isinstance(frame, dict):
        raise ValueError("command frame must be a JSON object")

    # 模式切换帧不需要发送 UDP 命令，返回 None 表示忽略
    if frame.get("type") == "mode":
        return None

    # 提取机械臂类型（自由度数量：5 或 7）
    arm = int(frame.get("arm") or frame.get("robotType") or 0)
    # 检查机械臂类型是否受支持
    if arm not in TARGET_COUNTS:
        raise ValueError(f"unsupported arm type: {arm}")

    # 提取控制模式名称并归一化
    mode_name = normalize_mode_name(frame.get("mode"))

    # 急停帧强制使用关节空间绝对位置模式（下发按下瞬间的当前关节角度）
    if frame.get("type") == "estop":
        mode_name = "joint_abs"

    # 将模式名称转换为数字代码
    mode_code = MODE_CODES.get(mode_name)
    if not mode_code:
        raise ValueError(f"unsupported mode: {mode_name}")

    # 查询该机械臂类型在当前模式下需要的目标值数量
    count = TARGET_COUNTS[arm].get(mode_code)
    if not count:
        raise ValueError(f"mode {mode_name} is not valid for arm {arm}")

    # 提取目标值列表
    target = command_target_values(frame, arm, mode_name, count)

    # 打包为二进制：小端序，3 字节魔数 'ctl' + 2 个 int32 + N 个 float32
    return struct.pack("<3sii" + "f" * count, CONTROL_MAGIC, arm, mode_code, *target)


def command_target_values(frame, arm, mode_name, count):
    """从命令帧中提取目标值列表
    根据控制模式从不同的字段中提取目标值。
    """
    # 急停帧：使用关节空间绝对位置（优先帧内传入的当前角度，否则取最近一次反馈角度）
    if frame.get("type") == "estop":
        source = frame.get("target")
        if source is None:
            source = frame.get("joints")
        if source is None:
            with LAST_FEEDBACK_LOCK:
                last_joints = LAST_FEEDBACK_JOINTS.get(arm)
            if last_joints and len(last_joints) >= count:
                source = last_joints[:count]
        if source is None:
            raise ValueError("estop requires current joint angles (no feedback received yet)")
        return float_list(source, count, "estop target")

    # 1. 关节空间绝对位置（包含原轨迹指令模式）
    if mode_name == "joint_abs":
        source = frame.get("target")
        if source is None:
            source = frame.get("joints")
        if isinstance(source, dict):
            names = frame.get("jointNames") or list(source.keys())
            source = [source.get(name) for name in names]
        if isinstance(source, (list, tuple)) and len(source) == arm - 1:
            # 6/4 列轨迹自动补入末位夹爪关节角（优先显式 gripper，否则取最近反馈末位关节角，兜底 0.0）
            gripper = frame.get("gripper")
            if gripper is None:
                with LAST_FEEDBACK_LOCK:
                    last_joints = LAST_FEEDBACK_JOINTS.get(arm)
                if last_joints and len(last_joints) >= arm and is_finite(last_joints[arm - 1]):
                    gripper = last_joints[arm - 1]
                else:
                    gripper = 0.0
            source = list(source) + [float(gripper)]
        return float_list(source, count, "joint_abs target")

    # 2. 关节空间速度控制
    if mode_name == "joint_vel":
        source = frame.get("target")
        if source is None:
            source = frame.get("velocities")
        if source is None:
            source = frame.get("joints")
        return float_list(source, count, "joint_vel target")

    # 6. 肘部空间位置速度（仅 7 功能）
    if mode_name == "elbow_vel":
        delta = frame.get("target")
        if delta is None:
            delta = frame.get("velocity")
        if delta is None:
            delta = frame.get("delta")
        if isinstance(delta, dict):
            return float_list([delta.get("x"), delta.get("y"), delta.get("z")], count, "elbow_vel target")
        return float_list(delta, count, "elbow_vel target")

    # 3/4/5. 末端空间：绝对位置 / 位置速度 / 位置增量
    if mode_name in ("carte_abs", "carte_vel", "carte_inc"):
        delta = frame.get("target")
        if delta is None:
            delta = frame.get("pose")
        if delta is None:
            delta = frame.get("velocity")
        if delta is None:
            delta = frame.get("increment")
        if delta is None:
            delta = frame.get("delta")
        if isinstance(delta, dict):
            order = (
                ["x", "y", "z", "roll", "pitch", "yaw", "gripper"]
                if arm == 7
                else ["x", "y", "z", "roll", "gripper"]
            )
            missing = [name for name in order if name not in delta]
            if missing:
                raise ValueError(
                    f"{mode_name} target for arm {arm} is missing keys: {missing}"
                )
            return float_list([delta.get(name) for name in order], count, f"{mode_name} target")
        return float_list(delta, count, f"{mode_name} target")

    # 不支持的模式
    raise ValueError(f"unsupported mode: {mode_name}")


def float_list(values, count, label):
    """验证并转换目标值列表
    Args:
        values: 原始值列表
        count: 期望的值数量
        label: 错误消息中的标签
    Returns:
        浮点数列表
    Raises:
        ValueError: 类型/数量/值无效时抛出
    """
    # 检查是否为列表或元组
    if not isinstance(values, (list, tuple)):
        raise ValueError(f"{label} must be an array")
    # 检查值数量是否匹配
    if len(values) != count:
        raise ValueError(f"{label} requires {count} values, got {len(values)}")
    # 逐个转换为浮点数并验证
    result = []
    for value in values:
        number = float(value)
        # 检查是否为有限数（排除 NaN 和 Inf）
        if not is_finite(number):
            raise ValueError(f"{label} contains non-finite value: {value}")
        result.append(number)
    return result


def is_finite(value):
    """检查浮点数是否为有限值（非 NaN、非 Inf）
    Args:
        value: 要检查的浮点数
    Returns:
        True 如果是有限值
    """
    # NaN 不等于自身（NaN != NaN 为 True）
    # 排除正无穷和负无穷
    return value == value and value not in (float("inf"), float("-inf"))


def set_sigma7_gripper_force_feedback(value):
    """记录从端反馈包尾的夹持力（正值 = 挤压），供 Sigma.7 夹爪力阱使用。"""
    global SIGMA7_GRIPPER_FORCE_FEEDBACK, SIGMA7_GRIPPER_FORCE_FEEDBACK_AT
    try:
        force = float(value)
    except (TypeError, ValueError):
        force = 0.0
    if not is_finite(force):
        force = 0.0
    with SIGMA7_GRIPPER_FORCE_FEEDBACK_LOCK:
        SIGMA7_GRIPPER_FORCE_FEEDBACK = force
        SIGMA7_GRIPPER_FORCE_FEEDBACK_AT = time.monotonic()


def set_sigma7_robot_gripper_status(value):
    """记录从端反馈包里的 gripper_status（整数），并在控制台打印。

    保留最近一次收到的值（状态量本身是幂等的）：反馈短时中断时继续沿用上一次
    的值，不会把“已夹住”突然变成 0；从端从没报过则为 0。
    打印克制：状态变化时立即打一行（限频 1 s，抖动不刷屏），状态不变时每 10 s
    打一行心跳，确认包里的字段确实被解析到了。
    """
    global SIGMA7_ROBOT_GRIPPER_STATUS, SIGMA7_LAST_GRIPPER_STATUS_REPORT_AT
    try:
        status = int(value)
    except (TypeError, ValueError):
        return
    status = max(-2147483648, min(2147483647, status))
    with SIGMA7_ROBOT_GRIPPER_STATUS_LOCK:
        previous = SIGMA7_ROBOT_GRIPPER_STATUS
        SIGMA7_ROBOT_GRIPPER_STATUS = status
    now = time.monotonic()
    if previous != status:
        if now - SIGMA7_LAST_GRIPPER_STATUS_REPORT_AT >= SIGMA7_GRIPPER_STATUS_LOG_INTERVAL_SEC:
            SIGMA7_LAST_GRIPPER_STATUS_REPORT_AT = now
            log(f"gripper_status={status} (was {previous})")
    elif now - SIGMA7_LAST_GRIPPER_STATUS_REPORT_AT >= SIGMA7_GRIPPER_STATUS_HEARTBEAT_SEC:
        SIGMA7_LAST_GRIPPER_STATUS_REPORT_AT = now
        log(f"gripper_status={status}")


# ─── 反馈接收与广播 ──────────────────────────────────────────────────

def feedback_source_allowed(source_ip):
    """判断反馈来源是否可接受

    discovery 模式下，只有已发现从机的 IP 会被接受；尚未发现从机时全部接受，
    以便把从机广播的反馈渲染出来。fixed/broadcast 模式不做来源过滤。
    """
    if COMMAND_TARGET_MODE != "discovery":
        return True
    target = ROBOT_DISCOVERY.current_target()
    if target is None:
        return True
    return source_ip == target[0]


def feedback_loop():
    """UDP 反馈接收主循环
    持续监听 UDP 反馈端口，接收机器人状态数据并广播给所有 WebSocket 客户端。
    出错时自动重连。
    """
    global ROBOT_WRENCH, ROBOT_WRENCH_AT
    while True:
        sock = None
        try:
            # 创建 UDP 套接字
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            disable_udp_connreset(sock)
            # 绑定到反馈端口
            sock.bind((FEEDBACK_BIND_HOST, FEEDBACK_PORT))
            log(f"UDP feedback listening on {FEEDBACK_BIND_HOST}:{FEEDBACK_PORT}")

            # 持续接收 UDP 数据包
            while True:
                # 接收数据包和发送方地址
                data, address = sock.recvfrom(UDP_BUFFER_SIZE)
                # discovery 模式下只接受已发现从机的反馈，避免同网段其它设备的广播帧混入
                if not feedback_source_allowed(address[0]):
                    if time.monotonic() - FEEDBACK_FILTER_LOG_AT[0] >= 5.0:
                        FEEDBACK_FILTER_LOG_AT[0] = time.monotonic()
                        log(
                            f"ignoring feedback from {address[0]}:{address[1]}; "
                            f"not the discovered robot ({ROBOT_DISCOVERY.describe()})"
                        )
                    continue
                try:
                    # 解码反馈数据包为字典
                    payload = decode_feedback_packet(data)
                    arm = payload["arm"]
                    if arm in FEEDBACK_COUNTS:
                        with LAST_FEEDBACK_LOCK:
                            LAST_FEEDBACK_JOINTS[arm] = list(payload.get("joints") or [])
                        update_sigma7_robot_type({"arm": arm})
                    if SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED and payload.get("has_gripper_force"):
                        set_sigma7_gripper_force_feedback(payload.get("gripper_force", 0.0))
                    if payload.get("has_wrench") and isinstance(payload.get("wrench"), dict):
                        wrench = payload["wrench"]
                        with ROBOT_WRENCH_LOCK:
                            ROBOT_WRENCH = (
                                float(wrench.get("fx", 0.0)),
                                float(wrench.get("fy", 0.0)),
                                float(wrench.get("fz", 0.0)),
                                float(wrench.get("mx", 0.0)),
                                float(wrench.get("my", 0.0)),
                                float(wrench.get("mz", 0.0)),
                            )
                            ROBOT_WRENCH_AT = time.monotonic()
                    # 夹爪状态（整数）透传到 Sigma.7 力控制帧末尾
                    gripper_status_present = payload.pop("_gripper_status_present", False)
                    if gripper_status_present:
                        set_sigma7_robot_gripper_status(payload["gripper_status"])
                    else:
                        with SIGMA7_ROBOT_GRIPPER_STATUS_LOCK:
                            payload["gripper_status"] = SIGMA7_ROBOT_GRIPPER_STATUS
                        now = time.monotonic()
                        if now - FEEDBACK_GRIPPER_STATUS_MISSING_LOG_AT[0] >= 5.0:
                            FEEDBACK_GRIPPER_STATUS_MISSING_LOG_AT[0] = now
                            log(
                                f"feedback from {address[0]}:{address[1]} has no "
                                f"gripper_status (bytes={len(data)}); keeping previous status"
                            )
                    # 添加来源地址信息
                    payload["source"] = f"{address[0]}:{address[1]}"
                    # 添加接收时间戳（毫秒）
                    payload["timestamp"] = int(time.time() * 1000)
                    # 广播给所有状态 WebSocket 客户端（按 STATE_PUSH_HZ 限频）
                    now = time.monotonic()
                    if STATE_PUSH_HZ <= 0 or now - STATE_PUSH_LAST[0] >= 1.0 / STATE_PUSH_HZ:
                        STATE_PUSH_LAST[0] = now
                        broadcast_state(payload)
                except Exception as error:
                    # 解码失败时丢弃数据包；日志限频到 5 秒一次，避免异常流刷屏拖慢反馈线程
                    FEEDBACK_ERROR_LOG_AT[1] += 1
                    if time.monotonic() - FEEDBACK_ERROR_LOG_AT[0] >= 5.0:
                        suppressed = FEEDBACK_ERROR_LOG_AT[1] - 1
                        FEEDBACK_ERROR_LOG_AT[0] = time.monotonic()
                        FEEDBACK_ERROR_LOG_AT[1] = 0
                        extra = f" ({suppressed} more suppressed)" if suppressed > 0 else ""
                        log(f"dropped feedback from {address[0]}:{address[1]}: {error}{extra}")

        except OSError as error:
            # UDP 套接字错误，等待后重试
            log(f"UDP feedback socket error: {error}; retrying in {REOPEN_DELAY:.1f}s")
            time.sleep(REOPEN_DELAY)
        finally:
            # 确保套接字被关闭
            if sock:
                try:
                    sock.close()
                except OSError:
                    pass


def _unpack_tail_status_or_force(data, offset, endian):
    """区分单个 4 字节尾部字段是 gripper_status (0..15) 还是 gripper_force"""
    candidate_int = struct.unpack_from(endian + "i", data, offset)[0]
    if 0 <= candidate_int <= 15:
        return candidate_int, True, 0.0, False
    candidate_float = struct.unpack_from(endian + "f", data, offset)[0]
    if is_finite(candidate_float):
        return 0, False, candidate_float, True
    return 0, False, 0.0, False


def _decode_sfb_feedback(data):
    """解码带 b'sfb' 魔数的新版反馈帧：
    'sfb'(3s) + arm(i) + q[N](Nf) + i[N](Nf) + [pose[N-1](f)] + [wrench[6](f)] + [fg(f)] + [gripper_status(i)]
    """
    if len(data) < 7:
        raise ValueError("sfb feedback packet is too short")

    arm = struct.unpack_from("<i", data, 3)[0]
    endian = "<"
    if arm not in FEEDBACK_COUNTS:
        arm_be = struct.unpack_from(">i", data, 3)[0]
        if arm_be in FEEDBACK_COUNTS:
            arm = arm_be
            endian = ">"
    if arm not in FEEDBACK_COUNTS:
        raise ValueError(f"unsupported sfb feedback arm type: {arm}")

    count = arm
    pose_len = count - 1
    base_bytes = 7 + 8 * count
    if len(data) < base_bytes:
        raise ValueError(f"sfb feedback requires at least {base_bytes} bytes, got {len(data)}")

    positions = list(struct.unpack_from(endian + "f" * count, data, 7))
    currents = list(struct.unpack_from(endian + "f" * count, data, 7 + count * 4))

    rem = len(data) - base_bytes
    offset = base_bytes
    pose_values = None
    wrench_values = None
    gripper_force = 0.0
    has_gripper_force = False
    gripper_status = 0
    gripper_status_present = False

    if rem == (pose_len + 8) * 4:
        pose_values = list(struct.unpack_from(endian + "f" * pose_len, data, offset))
        wrench_values = list(struct.unpack_from(endian + "6f", data, offset + pose_len * 4))
        gripper_force = struct.unpack_from(endian + "f", data, offset + (pose_len + 6) * 4)[0]
        has_gripper_force = True
        gripper_status = struct.unpack_from(endian + "i", data, offset + (pose_len + 7) * 4)[0]
        gripper_status_present = True
    elif rem == (pose_len + 7) * 4:
        pose_values = list(struct.unpack_from(endian + "f" * pose_len, data, offset))
        wrench_values = list(struct.unpack_from(endian + "6f", data, offset + pose_len * 4))
        gripper_status, gripper_status_present, gripper_force, has_gripper_force = (
            _unpack_tail_status_or_force(data, offset + (pose_len + 6) * 4, endian)
        )
    elif rem == (pose_len + 6) * 4:
        pose_values = list(struct.unpack_from(endian + "f" * pose_len, data, offset))
        wrench_values = list(struct.unpack_from(endian + "6f", data, offset + pose_len * 4))
    elif rem == (pose_len + 2) * 4:
        pose_values = list(struct.unpack_from(endian + "f" * pose_len, data, offset))
        gripper_force = struct.unpack_from(endian + "f", data, offset + pose_len * 4)[0]
        has_gripper_force = True
        gripper_status = struct.unpack_from(endian + "i", data, offset + (pose_len + 1) * 4)[0]
        gripper_status_present = True
    elif rem == (pose_len + 1) * 4:
        pose_values = list(struct.unpack_from(endian + "f" * pose_len, data, offset))
        gripper_status, gripper_status_present, gripper_force, has_gripper_force = (
            _unpack_tail_status_or_force(data, offset + pose_len * 4, endian)
        )
    elif rem == pose_len * 4:
        pose_values = list(struct.unpack_from(endian + "f" * pose_len, data, offset))
    elif rem == 8:
        gripper_force = struct.unpack_from(endian + "f", data, offset)[0]
        has_gripper_force = True
        gripper_status = struct.unpack_from(endian + "i", data, offset + 4)[0]
        gripper_status_present = True
    elif rem == 4:
        gripper_status, gripper_status_present, gripper_force, has_gripper_force = (
            _unpack_tail_status_or_force(data, offset, endian)
        )
    elif rem != 0:
        raise ValueError(f"unrecognised sfb feedback layout: arm={arm}, bytes={len(data)}, rem={rem}")

    end_effector_pose = None
    has_end_effector_pose = False
    if pose_values is not None and all(is_finite(value) for value in pose_values):
        pose_keys = ("x", "y", "z", "roll", "pitch", "yaw") if arm == 7 else ("x", "y", "z", "roll")
        end_effector_pose = dict(zip(pose_keys, pose_values))
        has_end_effector_pose = True

    wrench = None
    has_wrench = False
    if wrench_values is not None and all(is_finite(value) for value in wrench_values):
        wrench = dict(zip(("fx", "fy", "fz", "mx", "my", "mz"), wrench_values))
        has_wrench = True

    if not is_finite(gripper_force):
        gripper_force = 0.0
        has_gripper_force = False
    if gripper_status_present and not 0 <= gripper_status <= 15:
        gripper_status = 0
        gripper_status_present = False

    signature = ("sfb", arm, count, rem, len(data))
    if FEEDBACK_LAYOUT_SIGNATURE[0] != signature:
        FEEDBACK_LAYOUT_SIGNATURE[0] = signature
        log(
            f"feedback layout (sfb): arm={arm} joints={count} bytes={len(data)} "
            f"pose={'present' if has_end_effector_pose else 'missing'} "
            f"wrench={'present' if has_wrench else 'missing'} "
            f"fg={'present' if has_gripper_force else 'missing'} "
            f"gripper_status={'present' if gripper_status_present else 'missing'}"
        )

    return {
        "type": "feedback",
        "arm": arm,
        "robotType": str(arm),
        "joints": positions,
        "joint_position": positions,
        "joint_current": currents,
        "end_effector_pose": end_effector_pose,
        "has_end_effector_pose": has_end_effector_pose,
        "wrench": wrench,
        "has_wrench": has_wrench,
        "gripper_status": gripper_status,
        "gripper_force": gripper_force if SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED and has_gripper_force else 0.0,
        "has_gripper_force": has_gripper_force,
        "encoding": "sfb-le" if endian == "<" else "sfb-be",
        "_gripper_status_present": gripper_status_present,
    }


def decode_feedback_packet(data):
    """解码 UDP 反馈数据包
    支持 JSON 格式、带 b'sfb' 魔数的二进制格式以及兼容旧版无魔数二进制格式。
    """
    # 首先尝试 JSON 格式解码
    json_payload = decode_json_feedback(data)
    if json_payload is not None:
        return json_payload

    # 新版带 'sfb' 魔数的二进制格式
    if len(data) >= 3 and data[:3] == FEEDBACK_MAGIC:
        return _decode_sfb_feedback(data)

    # ── 旧版无魔数二进制格式解码（向后兼容）──
    if len(data) < 4:
        raise ValueError("feedback packet is too short")

    arm = struct.unpack_from("<i", data, 0)[0]
    endian = "<"
    if arm not in FEEDBACK_COUNTS:
        arm_be = struct.unpack_from(">i", data, 0)[0]
        if arm_be in FEEDBACK_COUNTS:
            arm = arm_be
            endian = ">"
    if arm not in FEEDBACK_COUNTS:
        raise ValueError(f"unsupported feedback arm type: {arm}")

    total_bytes = len(data)
    layout = None
    for tail_bytes in (8, 4, 0):
        remaining = total_bytes - 4 - tail_bytes
        if remaining < 8 or remaining % 8:
            continue
        joints = remaining // 8
        if not 1 <= joints <= 16:
            continue
        if tail_bytes:
            offset = 4 + 8 * joints
            candidate = struct.unpack_from(endian + "i", data, offset)[0]
            if not 0 <= candidate <= 15:
                continue
        layout = (joints, tail_bytes)
        break
    if layout is None:
        raise ValueError(
            f"unrecognised feedback layout: arm={arm}, bytes={total_bytes}"
        )

    count, tail_bytes = layout
    positions_offset = 4
    positions_end = positions_offset + count * 4
    currents_end = positions_end + count * 4
    gripper_status_end = currents_end + 4

    if len(data) < positions_end:
        raise ValueError(f"feedback packet requires at least {positions_end} bytes, got {len(data)}")

    positions = list(struct.unpack_from(endian + "f" * count, data, positions_offset))
    currents = []
    if len(data) >= currents_end:
        currents = list(struct.unpack_from(endian + "f" * count, data, positions_end))

    gripper_status = 0
    gripper_status_present = tail_bytes >= 4
    if gripper_status_present:
        gripper_status = struct.unpack_from(endian + "i", data, currents_end)[0]
    gripper_force = 0.0
    has_gripper_force = False
    gripper_force_end = gripper_status_end + 4
    if tail_bytes >= 8 and len(data) >= gripper_force_end:
        raw_force = struct.unpack_from(endian + "f", data, gripper_status_end)[0]
        if is_finite(raw_force):
            has_gripper_force = True
            if SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED:
                gripper_force = raw_force

    signature = ("legacy", arm, count, tail_bytes, total_bytes)
    if FEEDBACK_LAYOUT_SIGNATURE[0] != signature:
        FEEDBACK_LAYOUT_SIGNATURE[0] = signature
        mismatch = count != FEEDBACK_COUNTS[arm]
        log(
            f"feedback layout: arm={arm} joints={count}"
            + (f" (arm-table={FEEDBACK_COUNTS[arm]})" if mismatch else "")
            + f" bytes={total_bytes} tail={tail_bytes}B "
            f"gripper_status={'present' if gripper_status_present else 'missing'}"
        )

    return {
        "type": "feedback",
        "arm": arm,
        "robotType": str(arm),
        "joints": positions,
        "joint_position": positions,
        "joint_current": currents,
        "end_effector_pose": None,
        "has_end_effector_pose": False,
        "wrench": None,
        "has_wrench": False,
        "gripper_status": gripper_status,
        "gripper_force": gripper_force,
        "has_gripper_force": has_gripper_force,
        "encoding": "binary-le" if endian == "<" else "binary-be",
        "_gripper_status_present": gripper_status_present,
    }


def decode_json_feedback(data):
    """尝试将 UDP 数据解码为 JSON 反馈帧"""
    try:
        text = data.decode("utf-8").strip()
    except UnicodeDecodeError:
        return None

    if not text or text[0] not in "[{":
        return None

    payload = json.loads(text)

    if isinstance(payload, list):
        joints = [float(value) for value in payload]
        arm = 7 if len(joints) > 5 else 5
        return {
            "type": "feedback",
            "arm": arm,
            "robotType": str(arm),
            "joints": joints,
            "joint_position": joints,
            "joint_current": [],
            "end_effector_pose": None,
            "has_end_effector_pose": False,
            "wrench": None,
            "has_wrench": False,
            "gripper_status": 0,
            "gripper_force": 0.0,
            "has_gripper_force": False,
            "encoding": "json",
            "_gripper_status_present": False,
        }

    if not isinstance(payload, dict):
        raise ValueError("JSON feedback must be an object or array")

    joints = payload.get("joint_position") or payload.get("joints") or payload.get("jointAngles") or payload.get("angles")
    if not isinstance(joints, list):
        raise ValueError("JSON feedback is missing joint_position or joints array")
    joints = [float(value) for value in joints]

    currents = payload.get("joint_current") or payload.get("currents") or []
    if not isinstance(currents, list):
        currents = []
    currents = [float(value) for value in currents]

    arm = int(payload.get("arm") or payload.get("robotType") or (7 if len(joints) > 5 else 5))

    pose_raw = payload.get("end_effector_pose") or payload.get("endEffectorPose") or payload.get("pose")
    end_effector_pose = None
    has_end_effector_pose = False
    pose_keys = ("x", "y", "z", "roll", "pitch", "yaw") if arm == 7 else ("x", "y", "z", "roll")
    if isinstance(pose_raw, dict):
        if all(key in pose_raw and is_finite(float(pose_raw[key])) for key in pose_keys):
            end_effector_pose = {key: float(pose_raw[key]) for key in pose_keys}
            has_end_effector_pose = True
    elif isinstance(pose_raw, list) and len(pose_raw) >= len(pose_keys):
        vals = [float(pose_raw[idx]) for idx in range(len(pose_keys))]
        if all(is_finite(v) for v in vals):
            end_effector_pose = dict(zip(pose_keys, vals))
            has_end_effector_pose = True

    wrench_raw = payload.get("wrench")
    wrench = None
    has_wrench = False
    wrench_keys = ("fx", "fy", "fz", "mx", "my", "mz")
    if isinstance(wrench_raw, dict):
        if all(key in wrench_raw and is_finite(float(wrench_raw[key])) for key in wrench_keys):
            wrench = {key: float(wrench_raw[key]) for key in wrench_keys}
            has_wrench = True
    elif isinstance(wrench_raw, list) and len(wrench_raw) >= 6:
        vals = [float(wrench_raw[idx]) for idx in range(6)]
        if all(is_finite(v) for v in vals):
            wrench = dict(zip(wrench_keys, vals))
            has_wrench = True

    gripper_status_present = "gripper_status" in payload or "gripperStatus" in payload
    gripper_status = (
        int(payload.get("gripper_status", payload.get("gripperStatus")))
        if gripper_status_present
        else 0
    )
    has_gripper_force = any(key in payload for key in ("gripper_force", "gripperForce", "fg"))
    raw_gf = payload.get("gripper_force", payload.get("gripperForce", payload.get("fg", 0.0)))
    try:
        gf_val = float(raw_gf)
    except (TypeError, ValueError):
        gf_val = 0.0
        has_gripper_force = False
    if not is_finite(gf_val):
        gf_val = 0.0
        has_gripper_force = False
    gripper_force = gf_val if SIGMA7_GRIPPER_FORCE_FEEDBACK_ENABLED and has_gripper_force else 0.0

    return {
        "type": "feedback",
        "arm": arm,
        "robotType": str(arm),
        "joints": joints,
        "joint_position": joints,
        "joint_current": currents,
        "end_effector_pose": end_effector_pose,
        "has_end_effector_pose": has_end_effector_pose,
        "wrench": wrench,
        "has_wrench": has_wrench,
        "gripper_status": gripper_status,
        "gripper_force": gripper_force,
        "has_gripper_force": has_gripper_force,
        "encoding": "json",
        "_gripper_status_present": gripper_status_present,
    }


def broadcast_state(payload):
    """将反馈数据广播给所有连接的状态 WebSocket 客户端

    本函数只把帧放进各客户端的出站队列就返回，不做任何套接字写操作，
    因此某个客户端接收不过来时不会阻塞调用方（UDP 反馈线程）。
    Args:
        payload: 反馈数据字典
    """
    # 在锁保护下复制客户端集合（避免长时间持锁）
    with STATE_CLIENTS_LOCK:
        clients = list(STATE_CLIENTS)

    # 序列化一次，所有客户端复用同一份字节串
    text = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    for client in clients:
        client.send_frame(text, opcode=0x1)


# ─── WebSocket 服务器启动 ────────────────────────────────────────────

def serve_ws(port, handler_class):
    """启动 WebSocket 服务器（单端口，按路径分流；端口占用时自动重试）
    Args:
        port: 监听端口（状态 /state 与命令 /command 共用）
        handler_class: 处理器类（GatewayWsHandler）
    """
    while True:
        try:
            # 创建多线程 TCP 服务器
            with ThreadedTcpServer((HOST, port), handler_class) as server:
                log(f"websocket gateway listening on ws://{HOST}:{port} (/state, /command)")
                # 开始服务循环
                server.serve_forever()
        except OSError as error:
            # 端口占用等错误，等待后重试
            log(f"websocket gateway error: {error}; retrying in {REOPEN_DELAY:.1f}s")
            time.sleep(REOPEN_DELAY)


# ─── 主入口 ──────────────────────────────────────────────────────────

def main():
    """网关主函数：启动后台线程并保持运行"""
    # 日志输出命令目标策略与当前目标地址
    log(f"UDP command mode {COMMAND_TARGET_MODE}, target {UDP_SENDER.describe_target()}")
    # Omni 力帧目标策略：auto=同机回源端口、局域网回协议端口；也可固定 host/port
    force_mode = (
        f"fixed {OMNI_FORCE_HOST}:{OMNI_FORCE_PORT_FIXED or 8003}"
        if str(OMNI_FORCE_HOST).lower() not in {"auto", "discovery", ""}
        else f"auto (driver IP:{OMNI_FORCE_PORT_FIXED or 8003})"
    )
    log(f"Omni position listen UDP {OMNI_BIND_HOST}:{OMNI_POSITION_PORT}, force target {force_mode}")
    if COMMAND_TARGET_MODE == "discovery":
        # 通过从机广播报文自动学习地址，无需配置固定 IP
        ROBOT_DISCOVERY.start()
        log(f"waiting for robot beacon on UDP {DISCOVERY_PORT}")

    # 后台线程：反馈接收、WebSocket 网关、卡死巡检、Omni 收发、增量映射看门狗
    threads = [
        # UDP 反馈接收线程
        threading.Thread(target=feedback_loop, name="udp-feedback", daemon=True),
        # 单一 WebSocket 网关（/state + /command 同一端口）
        threading.Thread(target=serve_ws, args=(WS_PORT, GatewayWsHandler), daemon=True),
        # 卡死客户端巡检线程：写阻塞超过 WS_WRITE_STALL_SEC 的连接直接断开，让浏览器重连
        threading.Thread(target=ws_write_watchdog, name="ws-watchdog", daemon=True),
        # Omni 位置帧接收（UDP 8002）与力帧发送（UDP 8002）
        threading.Thread(target=omni_input_loop, name="omni-input", daemon=True),
        threading.Thread(target=omni_force_loop, name="omni-force", daemon=True),
        # 增量映射看门狗：设备断流时自动松手
        threading.Thread(target=haptic_watchdog, name="haptic-watchdog", daemon=True),
    ]
    if SIGMA7_ENABLED:
        threads.append(threading.Thread(target=SIGMA7_TRAP.run, name="sigma7-force-trap", daemon=True))
    log(
        "input sources: keyboard / gamepad / sigma7 / omni "
        f"(incremental mapping {HAPTIC_COMMAND_HZ:.0f}Hz, scale sigma7={SIGMA7_POSITION_SCALE} omni={OMNI_POSITION_SCALE})"
    )
    # 启动所有线程
    for thread in threads:
        thread.start()

    # 主线程保持运行，每小时唤醒一次
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        # Ctrl+C 退出前向 Omni 补发一帧全零力（若当前在线）
        with OMNI_CONN_LOCK:
            omni_online = OMNI_CONNECTED
        with OMNI_FORCE_STATUS_LOCK:
            omni_host = OMNI_FORCE_STATUS["host"]
            omni_port = OMNI_FORCE_STATUS["port"]
        if omni_online and omni_host and omni_port:
            close_sock = None
            try:
                close_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                zero_pkt = encode_omni_force_frame((0.0, 0.0, 0.0, 0.0, 0.0), HAPTIC.next_force_sequence())
                close_sock.sendto(zero_pkt, (omni_host, omni_port))
            except OSError:
                pass
            finally:
                if close_sock is not None:
                    try:
                        close_sock.close()
                    except OSError:
                        pass
        log("stopping")


# 脚本直接运行时启动网关
if __name__ == "__main__":
    main()