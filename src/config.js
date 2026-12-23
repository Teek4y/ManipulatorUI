// ============================================================================
// config.js - 机械臂控制系统的默认配置与配置管理模块
// ============================================================================
// 本模块定义了机械臂UI的全部默认配置参数，包括网络连接、视频流、机器人型号、
// 键盘/手柄映射等，并提供配置的深拷贝、合并、远程加载等工具函数。
// ============================================================================

// DEFAULT_CONFIG - 系统默认配置对象，包含所有可配置项的默认值
export const DEFAULT_CONFIG = {
  robotType: "7",                         // 默认使用七功能机械臂
  baseOrientation: "base-z-to-y-pos",     // 默认基座Z轴朝世界坐标Y+方向

  // network - 网络连接配置
  network: {
    // state - 状态反馈通道（与 command 共用同一个网关端口，靠路径 /state 区分角色）
    state: { ip: "127.0.0.1", port: 9000, path: "/state" },
    // command - 控制指令通道（同端口，路径 /command）
    command: { ip: "127.0.0.1", port: 9000, path: "/command" },
    // udp - UDP网关相关配置（WebSocket与UDP之间的桥接参数）
    udp: {
      wsHost: "127.0.0.1",           // WebSocket服务监听地址
      wsPort: 9000,                  // 网关WebSocket端口（/state 与 /command 共用）
      commandHost: "auto",           // 机械臂UDP指令目标地址：auto=局域网广播自动发现
      commandPort: 14550,            // 机械臂UDP指令目标端口
      feedbackBindHost: "0.0.0.0",   // UDP反馈绑定地址：0.0.0.0 同时收单播和广播
      feedbackPort: 14551,           // UDP反馈监听端口
      broadcastAddress: "255.255.255.255", // 局域网广播地址
      discoveryPort: 14552,          // 从机广播发现报文监听端口
      discoveryTimeoutSec: 3,        // 发现报文超时时间（秒）
      discoveryName: ""              // 只接受指定名字的从机，留空表示任意从机
    },
    // haptic - 增量位置映射（Sigma.7 / Omni 共用一套桥接参数）
    haptic: {
      enabled: true,         // 增量映射总开关
      commandHz: 50,         // 增量指令下发频率
      stateHz: 20,           // 相对位置推送到面板的频率
      deviceTimeoutSec: 0.5  // 设备断流多久自动松手并补发停车帧
    },
    // omni - Omni 手柄：8002 收位置帧，8003 发力控制帧
    omni: {
      host: "0.0.0.0",       // 位置帧监听地址
      positionPort: 8002,    // 位置帧入端口
      forceHost: "auto",     // 力帧目标：auto=自动按位置报文来源判定
      forcePort: 8003,       // 力帧端口：8003
      forceRateHz: 100,      // 力帧发送频率
      positionTimeoutSec: 0.5
    },
    sendRateHz: 30,        // 控制指令发送频率（Hz）
    stateRenderHz: 15,     // 状态渲染刷新频率（Hz）
    commandFrameViewHz: 10 // 指令帧UI刷新频率（Hz）
  },

  // control - 速度与控制默认参数
  control: {
    sendRate: 30,          // 控制指令发送频率（Hz）
    linearSpeed: 0.02,     // 末端/肘部平移速度（m/s）
    angularSpeed: 0.2,     // 末端姿态调整速度（°/s）
    jointSpeed: 0.2        // 关节空间速度（°/s）
  },

  // video - 视频流配置
  video: {
    transport: "auto",     // 视频传输方式：auto/proxy/mjpeg/usb
    // gatewayApi - RTSP视频路由模板，与页面同源（4173），不再单独开视频端口
    gatewayApi: "/api/stream?url={encodedUrl}",
    // proxyTemplate - 视频代理URL模板，用于将RTSP流代理为浏览器可播放的格式
    proxyTemplate: "http://127.0.0.1:8888/stream?src={encodedUrl}",
    defaultUrl: "rtsp://192.168.1.168:8554/0" // 默认RTSP视频流地址
  },

  // robots - 各型号机械臂的配置
  robots: {
    // "5" - 五功能机械臂配置
    "5": {
      label: "5功能机械臂",                              // 显示名称
      urdf: "urdf/arm5/urdf/shenhao_rov_urdf.urdf",     // URDF模型文件路径
      assetRoot: "urdf/arm5",                            // 模型资源根目录
      packageName: "shenhao_rov_urdf",                   // ROS包名（用于package://路径解析）
      jointSigns: [1, 1, 1, 1, 1],                      // 各关节方向符号（1或-1，用于翻转关节方向）
      jointOffsets: [0, 0, 0, 0, 0],                     // 各关节偏移量（弧度）
      baseOrientation: "base-z-to-z-pos"                // 基座Z轴朝世界坐标Z+方向
    },
    // "7" - 七功能机械臂配置
    "7": {
      label: "7功能机械臂",
      urdf: "urdf/arm7/urdf/arm7.urdf",
      assetRoot: "urdf/arm7",
      packageName: "arm7",
      jointSigns: [1, 1, 1, 1, 1, 1, 1],
      jointOffsets: [0, 0, 0, 0, 0, 0, 0],
      baseOrientation: "base-z-to-y-pos"
    }
  },

  // keyboard - 键盘按键映射配置，分为三种控制模式
  keyboard: {
    // cartesian - 笛卡尔空间控制模式（控制末端执行器的位姿）
    cartesian: {
      w: { axis: "z", value: 1 },       // W键：Z轴正方向移动
      s: { axis: "z", value: -1 },      // S键：Z轴负方向移动
      a: { axis: "y", value: -1 },      // A键：Y轴负方向移动
      d: { axis: "y", value: 1 },       // D键：Y轴正方向移动
      q: { axis: "x", value: -1 },      // Q键：X轴负方向移动
      e: { axis: "x", value: 1 },       // E键：X轴正方向移动
      j: { axis: "yaw", value: -1, robot: "7" },   // J键：偏航负方向（仅7功能）
      l: { axis: "yaw", value: 1,  robot: "7" },   // L键：偏航正方向（仅7功能）
      i: { axis: "pitch", value: 1, robot: "7" },   // I键：俯仰正方向（仅7功能）
      k: { axis: "pitch", value: -1, robot: "7" },  // K键：俯仰负方向（仅7功能）
      ArrowLeft: { axis: "roll", value: -1 },  // 左箭头：翻滚负方向
      ArrowRight: { axis: "roll", value: 1 },  // 右箭头：翻滚正方向
      ArrowUp: { axis: "gripper", value: 1 },   // 上箭头：夹爪夹紧
      ArrowDown: { axis: "gripper", value: -1 } // 下箭头：夹爪松开
    },
    // joint - 关节空间控制模式（直接控制各关节角度）
    joint: {
      w: { joint: 0, value: 1 },       // W键：关节0正转
      s: { joint: 0, value: -1 },      // S键：关节0反转
      a: { joint: 1, value: -1 },      // A键：关节1反转
      d: { joint: 1, value: 1 },       // D键：关节1正转
      q: { joint: 2, value: -1 },      // Q键：关节2反转
      e: { joint: 2, value: 1 },       // E键：关节2正转
      i: { joint: 3, value: 1, robot: "7" },   // I键：关节3正转（仅7功能）
      k: { joint: 3, value: -1, robot: "7" },  // K键：关节3反转（仅7功能）
      j: { joint: 4, value: -1, robot: "7" },  // J键：关节4反转（仅7功能）
      l: { joint: 4, value: 1, robot: "7" },   // L键：关节4正转（仅7功能）
      ArrowLeft: { joint: "penultimate", value: -1 }, // 左箭头：倒数第二关节反转
      ArrowRight: { joint: "penultimate", value: 1 }, // 右箭头：倒数第二关节正转
      ArrowUp: { joint: "last", value: 1 },           // 上箭头：最后一个关节正转
      ArrowDown: { joint: "last", value: -1 }         // 下箭头：最后一个关节反转
    },
    // elbow - 肘部控制模式（仅7功能机械臂可用，控制肘部xyz三轴）
    elbow: {
      w: { axis: "x", value: 1 },      // W键：X轴正方向
      s: { axis: "x", value: -1 },     // S键：X轴负方向
      a: { axis: "y", value: -1 },     // A键：Y轴负方向
      d: { axis: "y", value: 1 },      // D键：Y轴正方向
      q: { axis: "z", value: -1 },     // Q键：Z轴负方向
      e: { axis: "z", value: 1 }       // E键：Z轴正方向
    }
  },

  // gamepad - 游戏手柄映射配置
  gamepad: {
    deadZone: 0.18,  // 手柄摇杆死区阈值，低于此值的输入将被忽略
    // axes - 手柄摇杆映射
    axes: {
      leftY: { index: 1, target: "z", scale: -1 },    // 左摇杆Y轴 → Z轴（反向）
      leftX: { index: 0, target: "y", scale: 1 },     // 左摇杆X轴 → Y轴
      rightY: { index: 3, target: "pitch", scale: -1 }, // 右摇杆Y轴 → 俯仰（反向）
      rightX: { index: 2, target: "yaw", scale: 1 }     // 右摇杆X轴 → 偏航
    },
    // buttons - 手柄按钮映射
    buttons: {
      leftShoulder: { index: 4, target: "roll", value: -1 },   // 左肩键 → 翻滚负方向
      rightShoulder: { index: 5, target: "roll", value: 1 },   // 右肩键 → 翻滚正方向
      leftTrigger: { index: 6, target: "gripper", value: -1 }, // 左扳机 → 夹爪松开
      rightTrigger: { index: 7, target: "gripper", value: 1 }, // 右扳机 → 夹爪夹紧
      dpadUp: { index: 12, target: "x", value: 1 },            // 方向键上 → X轴正方向
      dpadDown: { index: 13, target: "x", value: -1 }          // 方向键下 → X轴负方向
    }
  }
};

// cloneConfig - 深拷贝配置对象
// 利用JSON序列化/反序列化实现完全独立的深拷贝，避免引用共享
export function cloneConfig(config) {
  return JSON.parse(JSON.stringify(config));
}

// mergeConfig - 递归合并配置对象
// base: 基础配置（默认值），patch: 补丁配置（用户自定义值）
// 数组类型直接替换，对象类型递归合并，其他类型直接覆盖
export function mergeConfig(base, patch) {
  // 如果补丁为空或非对象，返回基础配置的深拷贝
  if (!patch || typeof patch !== "object") {
    return cloneConfig(base);
  }

  // 根据基础配置类型创建合并结果的初始容器
  const merged = Array.isArray(base) ? [...base] : { ...base };
  // 遍历补丁中的每个键值对
  for (const [key, value] of Object.entries(patch)) {
    if (Array.isArray(value)) {
      // 数组类型：直接用新数组替换（不做逐元素合并）
      merged[key] = [...value];
    } else if (value && typeof value === "object") {
      // 对象类型：递归合并基础配置中对应键的值
      merged[key] = mergeConfig(base?.[key] ?? {}, value);
    } else {
      // 基本类型：直接用补丁值覆盖
      merged[key] = value;
    }
  }
  return merged;
}

// loadConfigFromUrl - 从外部JSON文件加载配置并与默认配置合并
// url: 配置文件路径，默认为"./config/control-config.json"
// 加载失败时返回纯默认配置，不会抛出异常
export async function loadConfigFromUrl(url = "./config/control-config.json") {
  // 先获取默认配置的深拷贝作为基础
  const defaults = cloneConfig(DEFAULT_CONFIG);
  try {
    // 使用fetch请求外部配置文件，禁用缓存确保获取最新版本
    const response = await fetch(url, { cache: "no-store" });
    // 如果请求失败（非2xx状态码），返回默认配置
    if (!response.ok) {
      return defaults;
    }
    // 解析JSON配置
    const externalConfig = await response.json();
    // 将外部配置作为补丁递归合并到默认配置上
    return mergeConfig(defaults, externalConfig);
  } catch {
    // 任何异常（网络错误、JSON解析错误等）均返回默认配置
    return defaults;
  }
}

// buildWebSocketUrl - 根据IP、端口和路径构建WebSocket URL
// ip: 服务器IP地址，port: 端口号，path: 可选的URL路径
// 返回格式：ws://{ip}:{port}/{path}（路径前缀的斜杠会被规范化）
export function buildWebSocketUrl(ip, port, path = "") {
  // 去除路径前缀的多余斜杠，确保路径格式规范
  const normalizedPath = path ? `/${String(path).replace(/^\/+/, "")}` : "";
  // 拼接完整的WebSocket URL
  return `ws://${ip}:${port}${normalizedPath}`;
}
