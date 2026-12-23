// ============================================================================
// network.js - WebSocket通信通道与状态帧解析模块
// ============================================================================
// 本模块实现了WebSocket通信通道的封装（自动重连、状态管理）以及
// 机械臂状态反馈帧的解析（支持JSON/逗号分隔/命名关节等多种格式）。
// ============================================================================

// WebSocketChannel - WebSocket通道类，继承EventTarget以支持自定义事件
// 提供自动重连、状态管理、帧发送等功能，用于状态反馈和控制指令通信
export class WebSocketChannel extends EventTarget {
  // constructor - 构造函数
  // label: 通道标签（如"state"或"command"），用于调试和日志
  // options: 配置选项
  //   autoReconnect: 是否自动重连，默认true
  //   reconnectDelayMs: 初始重连延迟毫秒数，默认1000
  //   maxReconnectDelayMs: 最大重连延迟毫秒数，默认5000
  constructor(label, options = {}) {
    super(); // 调用EventTarget构造函数，启用事件派发能力
    this.label = label;                     // 通道标签
    this.socket = null;                     // WebSocket实例引用
    this.url = "";                          // 当前连接的URL
    this.state = "idle";                    // 通道状态：idle/connecting/reconnecting/open/closed/error
    this.manualClose = false;               // 是否为手动关闭（手动关闭不触发自动重连）
    this.reconnectTimer = null;             // 重连定时器ID
    this.reconnectAttempt = 0;              // 当前重连尝试次数（用于计算递增延迟）
    this.autoReconnect = options.autoReconnect ?? true;         // 自动重连开关
    this.reconnectDelayMs = options.reconnectDelayMs ?? 1000;   // 初始重连延迟
    this.maxReconnectDelayMs = options.maxReconnectDelayMs ?? 5000; // 最大重连延迟
  }

  // connected - 只读属性，判断WebSocket是否已连接（OPEN状态）
  get connected() {
    return this.socket?.readyState === WebSocket.OPEN;
  }

  // connecting - 只读属性，判断是否正在首次连接中
  get connecting() {
    return this.state === "connecting";
  }

  // reconnecting - 只读属性，判断是否正在重连中
  get reconnecting() {
    return this.state === "reconnecting";
  }

  // active - 只读属性，判断通道是否处于活跃状态（已连接/连接中/重连中）
  get active() {
    return this.connected || this.connecting || this.reconnecting;
  }

  // connect - 建立WebSocket连接
  // url: WebSocket服务端地址
  connect(url) {
    this.clearReconnectTimer(); // 清除可能存在的重连定时器
    // 如果已有旧连接，先关闭
    if (this.socket && this.socket.readyState < WebSocket.CLOSING) {
      this.socket.close();
    }
    this.url = url;                   // 记录目标URL
    this.manualClose = false;         // 重置手动关闭标志
    this.reconnectAttempt = 0;        // 重置重连计数
    this.openSocket();                // 发起WebSocket连接
  }

  // openSocket - 实际打开WebSocket连接的方法
  // 处理连接、断开、错误和消息四种事件
  openSocket() {
    if (!this.url) {
      return; // 无URL时不连接
    }
    // 根据是否为重连尝试设置状态
    this.state = this.reconnectAttempt ? "reconnecting" : "connecting";
    this.dispatchStatus(this.state); // 派发状态变更事件

    let socket;
    try {
      socket = new WebSocket(this.url); // 创建WebSocket实例
    } catch {
      // URL无效等异常时调度重连
      this.scheduleReconnect();
      return;
    }
    this.socket = socket; // 保存socket引用

    // 连接成功事件
    socket.addEventListener("open", () => {
      // 防止旧socket的事件干扰（连接期间可能已发起新连接）
      if (this.socket !== socket) {
        return;
      }
      this.state = "open";            // 更新状态为已连接
      this.reconnectAttempt = 0;      // 重置重连计数
      this.dispatchStatus("open");    // 派发状态变更事件
    });

    // 连接关闭事件
    socket.addEventListener("close", () => {
      if (this.socket !== socket) {
        return;
      }
      this.socket = null;             // 清除socket引用
      this.state = "closed";          // 更新状态为已关闭
      this.dispatchStatus("closed");  // 派发状态变更事件
      // 非手动关闭时触发自动重连
      if (!this.manualClose) {
        this.scheduleReconnect();
      }
    });

    // 连接错误事件
    socket.addEventListener("error", () => {
      if (this.socket !== socket) {
        return;
      }
      this.state = "error";           // 更新状态为错误
      this.dispatchStatus("error");   // 派发状态变更事件
    });

    // 收到消息事件
    socket.addEventListener("message", (event) => {
      if (this.socket !== socket) {
        return;
      }
      // 将原始消息数据作为detail派发给订阅者
      this.dispatchEvent(new CustomEvent("message", { detail: event.data }));
    });
  }

  // disconnect - 主动断开WebSocket连接
  // 设置manualClose标志以阻止自动重连
  disconnect() {
    this.manualClose = true;              // 标记为手动关闭
    this.clearReconnectTimer();            // 清除重连定时器
    // 关闭WebSocket连接
    if (this.socket && this.socket.readyState < WebSocket.CLOSING) {
      this.socket.close();
    }
    this.socket = null;                   // 清除socket引用
    this.state = "closed";                // 更新状态
    this.reconnectAttempt = 0;            // 重置重连计数
    this.dispatchStatus("closed");        // 派发状态变更事件
  }

  // scheduleReconnect - 调度自动重连
  // 使用指数退避策略：延迟随重连次数递增，但不超过最大延迟
  scheduleReconnect() {
    // 不自动重连、手动关闭、已有重连定时器、无URL时跳过
    if (!this.autoReconnect || this.manualClose || this.reconnectTimer || !this.url) {
      return;
    }
    this.reconnectAttempt += 1; // 增加重连计数
    // 计算延迟：初始延迟 × 尝试次数，但不超过最大延迟
    const delay = Math.min(this.maxReconnectDelayMs, this.reconnectDelayMs * this.reconnectAttempt);
    this.state = "reconnecting";
    this.dispatchStatus("reconnecting", { delay }); // 派发重连状态（含延迟信息）
    // 设置定时器尝试重连
    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null;
      this.openSocket(); // 尝试重新连接
    }, delay);
  }

  // clearReconnectTimer - 清除重连定时器
  clearReconnectTimer() {
    if (this.reconnectTimer) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  // dispatchStatus - 派发状态变更自定义事件
  // state: 状态字符串，extra: 额外信息（如重连延迟）
  dispatchStatus(state, extra = {}) {
    this.dispatchEvent(new CustomEvent("status", {
      detail: {
        state,                              // 通道状态
        url: this.url,                      // 连接URL
        reconnectAttempt: this.reconnectAttempt, // 当前重连次数
        ...extra                            // 额外信息
      }
    }));
  }

  // sendFrame - 发送数据帧
  // frame: 字符串或对象（对象会自动JSON序列化）
  // 返回true表示发送成功，false表示未连接
  sendFrame(frame) {
    const text = typeof frame === "string" ? frame : JSON.stringify(frame);
    if (this.connected) {
      this.socket.send(text); // 通过WebSocket发送文本帧
      return true;
    }
    return false; // 未连接时返回false
  }
}

// parseStateFrame - 异步解析状态反馈帧
// data: WebSocket消息数据（字符串/Blob/ArrayBuffer）
// robot: URDF机器人模型对象，用于命名关节匹配
// 返回: { joints: number[], currents?: number[], raw: any } 或 null
export async function parseStateFrame(data, robot) {
  // 将消息数据转换为文本
  const text = await toText(data);
  if (!text.trim()) {
    return null; // 空文本返回null
  }

  // 尝试JSON解析
  const json = parseJson(text);
  if (json !== null) {
    return parseJsonState(json, robot); // JSON格式解析
  }

  // 非JSON：尝试逗号/空格/分号分隔的数值列表
  const values = text.split(/[,\s;]+/).map(Number).filter(Number.isFinite);
  if (values.length) {
    // 截取到机器人关节数量
    const count = values.length >= 14 ? 7 : robot.movableJoints.length;
    return {
      joints: values.slice(0, count),
      currents: values.length >= count * 2 ? values.slice(count, count * 2) : [],
      raw: text
    };
  }

  return null; // 无法解析返回null
}

// parseJsonState - 解析JSON格式的状态数据
// 支持多种JSON结构：数组、含joints/jointAngles/angles/data/state字段的对象、命名关节对象
function parseJsonState(payload, robot) {
  // 顶层是数组：直接作为关节角度值
  if (Array.isArray(payload)) {
    return { joints: payload.map(Number), currents: [], raw: payload };
  }

  // 尝试从常见字段名中提取关节数据
  const source = payload.joints       // 标准字段名
    ?? payload.joint_position
    ?? payload.jointPosition
    ?? payload.jointAngles  // 备选字段名1
    ?? payload.angles       // 备选字段名2
    ?? payload.data         // 备选字段名3
    ?? payload.state;       // 备选字段名4
  const currentSource = payload.joint_current
    ?? payload.jointCurrent
    ?? payload.currents
    ?? payload.current;

  // 提取到的是数组：直接作为关节角度值
  if (Array.isArray(source)) {
    const rawArm = payload.arm ?? payload.robotType;
    const arm = rawArm === 5 || rawArm === "5" ? "5" : rawArm === 7 || rawArm === "7" ? "7" : null;
    const endEffectorPose = payload.end_effector_pose ?? payload.endEffectorPose ?? null;
    const hasEndEffectorPose = Boolean(
      payload.has_end_effector_pose
      && endEffectorPose
      && typeof endEffectorPose === "object"
      && Number.isFinite(Number(endEffectorPose.x))
      && Number.isFinite(Number(endEffectorPose.y))
      && Number.isFinite(Number(endEffectorPose.z))
      && Number.isFinite(Number(endEffectorPose.roll))
    );
    const wrench = payload.wrench && typeof payload.wrench === "object" ? payload.wrench : null;
    const hasWrench = Boolean(payload.has_wrench && wrench);
    const hasGripperForce = Boolean(payload.has_gripper_force);
    const gripperForce = Number.isFinite(Number(payload.gripper_force)) ? Number(payload.gripper_force) : 0;
    const gripperStatus = Number.isFinite(Number(payload.gripper_status)) ? Number(payload.gripper_status) : 0;
    return {
      arm,
      robotType: arm,
      joints: source.map(Number),
      currents: Array.isArray(currentSource) ? currentSource.map(Number) : [],
      endEffectorPose,
      hasEndEffectorPose,
      wrench,
      hasWrench,
      gripperForce,
      hasGripperForce,
      gripperStatus,
      raw: payload
    };
  }

  // 提取到的是对象：尝试按关节名匹配
  if (source && typeof source === "object") {
    const namedValues = readNamedJointValues(source, robot);
    const namedCurrents = currentSource && typeof currentSource === "object"
      ? readNamedJointValues(currentSource, robot)
      : [];
    return namedValues ? { joints: namedValues, currents: namedCurrents || [], raw: payload } : null;
  }

  // 最后尝试从payload顶层按关节名匹配
  const namedValues = readNamedJointValues(payload, robot);
  return namedValues ? { joints: namedValues, currents: [], raw: payload } : null;
}

// readNamedJointValues - 从对象中按关节名读取关节角度值
// 支持关节名、joint1/Joint1等别名
function readNamedJointValues(source, robot) {
  let matched = false; // 是否至少匹配到一个关节
  const joints = robot.movableJoints.map((joint, index) => {
    // 按优先级尝试：关节名 > jointN > JointN
    const value = source[joint.name] ?? source[`joint${index + 1}`] ?? source[`Joint${index + 1}`];
    if (value !== undefined) {
      matched = true; // 标记已匹配
    }
    return Number(value ?? 0); // 未匹配的关节默认为0
  });
  return matched ? joints : null; // 至少匹配一个才返回结果
}

// parseJson - 安全的JSON解析，失败返回null
function parseJson(text) {
  try {
    return JSON.parse(text);
  } catch {
    return null;
  }
}

// toText - 异步将WebSocket消息数据转换为文本
// 支持字符串、Blob、ArrayBuffer三种类型
async function toText(data) {
  if (typeof data === "string") {
    return data; // 字符串直接返回
  }
  if (data instanceof Blob) {
    return data.text(); // Blob使用text()方法读取
  }
  if (data instanceof ArrayBuffer) {
    return new TextDecoder().decode(data); // ArrayBuffer使用TextDecoder解码
  }
  return String(data ?? ""); // 其他类型转为字符串
}
