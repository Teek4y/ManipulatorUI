// ============================================================================
// control.js - 机械臂输入控制器模块
// ============================================================================
// 本模块实现了机械臂的输入控制逻辑，包括键盘和游戏手柄的输入采集、
// 多种控制模式（笛卡尔/关节/肘部）的指令计算，以及按键映射表的生成。
// ============================================================================

// CARTESIAN_AXES - 笛卡尔模式下的控制轴列表（含末端位姿和夹爪）
const CARTESIAN_AXES = ["z", "y", "x", "roll", "pitch", "yaw", "gripper"];
// ELBOW_AXES - 肘部模式下的控制轴列表（仅xyz三轴平移）
const ELBOW_AXES = ["x", "y", "z"];
// 速度控制模式集合（仅这些模式使用键盘/手柄实时轮询控制）
const VELOCITY_MODES = new Set(["joint_vel", "carte_vel", "elbow_vel"]);

// InputController - 输入控制器类，继承EventTarget以支持自定义事件
// 负责管理键盘/手柄输入，计算控制指令，并发出活动事件通知UI更新
export class InputController extends EventTarget {
  constructor(config) {
    super(); // 调用EventTarget构造函数，启用事件派发能力
    this.config = config;       // 保存配置对象（含键盘/手柄映射）
    this.robotType = "7";       // 当前机械臂类型，默认7功能
    this.mode = "carte_vel";    // 当前控制模式，默认末端空间位姿速度
    this.pressed = new Set();   // 当前按下的按键集合
    this.gamepad = null;        // 当前游戏手柄引用（暂未使用）
    this.lastGamepadName = "";  // 上次检测到的手柄名称，用于变化检测
    this.polling = false;       // 手柄轮询标志
    this.locked = false;        // 急停锁定标志，锁定时忽略所有输入
    // 输入通道开关：四种输入设备互斥，切到 Sigma.7 / Omni 时把键盘与手柄关掉，
    // 避免两路设备同时累积指令。
    this.enabled = { keyboard: true, gamepad: true };
  }

  // setEnabled - 开关键盘 / 手柄输入通道
  // 关闭时立刻清空已按下的按键，防止松手帧丢失造成"粘键"
  setEnabled({ keyboard, gamepad } = {}) {
    if (typeof keyboard === "boolean") {
      this.enabled.keyboard = keyboard;
    }
    if (typeof gamepad === "boolean") {
      this.enabled.gamepad = gamepad;
    }
    if (!this.enabled.keyboard || !this.enabled.gamepad) {
      this.pressed.clear();
      this.lastGamepadName = "";
    }
    this.emitActivity();
  }

  // start - 启动输入控制器，绑定所有事件监听
  start() {
    // 监听键盘按下事件
    window.addEventListener("keydown", (event) => this.handleKeyDown(event));
    // 监听键盘释放事件
    window.addEventListener("keyup", (event) => this.handleKeyUp(event));
    // 监听焦点进入事件：如果焦点进入可编辑元素（如输入框），清除按键状态
    // 避免在输入框中按键时仍触发机械臂控制
    window.addEventListener("focusin", (event) => {
      if (isEditableTarget(event.target) && this.pressed.size) {
        this.pressed.clear();   // 清除所有按键记录
        this.emitActivity();    // 通知UI按键状态已变化
      }
    });
    // 监听窗口失焦事件：窗口失去焦点时清除按键状态
    // 避免切换窗口后按键"粘滞"问题
    window.addEventListener("blur", () => {
      this.pressed.clear();
      this.emitActivity();
    });
    // 监听手柄连接事件
    window.addEventListener("gamepadconnected", () => this.emitActivity());
    // 监听手柄断开事件
    window.addEventListener("gamepaddisconnected", () => this.emitActivity());
    // 启动手柄轮询循环
    this.polling = true;
    this.pollGamepad();
  }

  // setConfig - 更新配置对象
  setConfig(config) {
    this.config = config;
    this.emitActivity(); // 通知UI更新
  }

  // setRobotType - 设置机械臂类型
  // 如果切换到非7功能机械臂但当前处于肘部模式，自动切换回末端空间位姿速度模式
  setRobotType(robotType) {
    this.robotType = String(robotType);
    // 肘部模式仅7功能机械臂支持，5功能时自动退回末端速度模式
    if (this.robotType !== "7" && this.mode === "elbow_vel") {
      this.mode = "carte_vel";
    }
    this.emitActivity();
  }

  // setMode - 设置控制模式
  // 非速度模式下清除按键和手柄状态，避免干扰绝对位置输入或轨迹执行
  setMode(mode) {
    this.mode = mode;
    if (!VELOCITY_MODES.has(mode)) {
      this.pressed.clear();
      this.lastGamepadName = "";
    }
    this.emitActivity();
  }

  // setLocked - 设置急停锁定状态
  // 锁定时清除所有按键和手柄状态
  setLocked(locked) {
    this.locked = Boolean(locked);
    this.pressed.clear();
    this.lastGamepadName = "";
    this.emitActivity();
  }

  // clear - 清除所有按键状态
  clear() {
    this.pressed.clear();
    this.emitActivity();
  }

  // computeCommand - 根据当前输入状态和控制模式计算速度控制指令
  // tuning: 速度参数对象 { linearSpeed, angularSpeed, jointSpeed }
  computeCommand(tuning) {
    const timestamp = Date.now(); // 当前时间戳
    const activeKeys = [...this.pressed]; // 当前活跃按键列表
    const linearSpeed = Number(tuning?.linearSpeed ?? tuning?.cartesianStep ?? 0.02);
    const angularSpeed = Number(tuning?.angularSpeed ?? tuning?.rotationStep ?? 0.2);
    const jointSpeed = Number(tuning?.jointSpeed ?? tuning?.jointStep ?? 0.2);

    // 获取手柄输入（锁定、非速度模式或手柄通道关闭时不读取手柄）
    const gamepad = this.locked || !VELOCITY_MODES.has(this.mode) || !this.enabled.gamepad
      ? null
      : this.getPrimaryGamepad();

    // ---- 关节空间速度控制 (mode=2 joint_vel) ----
    if (this.mode === "joint_vel") {
      const velocities = new Array(this.jointCount()).fill(0);
      this.applyKeyboardJoint(velocities);
      this.applyGamepadJoint(velocities, gamepad);
      const scaled = velocities.map((value) => clamp(value, -1, 1) * jointSpeed);
      return {
        type: "control",
        mode: "joint_vel",
        robotType: this.robotType,
        timestamp,
        velocities: scaled,
        normalized: velocities.map((value) => clamp(value, -1, 1)),
        activeKeys,
        gamepad: gamepadSummary(gamepad)
      };
    }

    // ---- 肘部空间位姿速度控制 (mode=6 elbow_vel) ----
    if (this.mode === "elbow_vel") {
      const axes = zeroAxes(ELBOW_AXES);
      this.applyKeyboardAxes(axes, "elbow");
      this.applyGamepadAxes(axes, gamepad);
      return {
        type: "control",
        mode: "elbow_vel",
        robotType: this.robotType,
        timestamp,
        velocity: {
          x: clamp(axes.x, -1, 1) * linearSpeed,
          y: clamp(axes.y, -1, 1) * linearSpeed,
          z: clamp(axes.z, -1, 1) * linearSpeed
        },
        normalized: clampObject(axes),
        activeKeys,
        gamepad: gamepadSummary(gamepad)
      };
    }

    // ---- 末端空间位姿速度控制 (mode=4 carte_vel) ----
    const axes = zeroAxes(CARTESIAN_AXES);
    this.applyKeyboardAxes(axes, "cartesian");
    this.applyGamepadAxes(axes, gamepad);
    if (this.robotType !== "7") {
      axes.pitch = 0;
      axes.yaw = 0;
    }

    const command = {
      x: clamp(axes.z, -1, 1) * linearSpeed,
      y: clamp(axes.y, -1, 1) * linearSpeed,
      z: clamp(axes.x, -1, 1) * linearSpeed,
      roll: clamp(axes.roll, -1, 1) * angularSpeed,
      pitch: clamp(axes.pitch, -1, 1) * angularSpeed,
      yaw: clamp(axes.yaw, -1, 1) * angularSpeed,
      gripper: clamp(axes.gripper, -1, 1)
    };

    return {
      type: "control",
      mode: "carte_vel",
      robotType: this.robotType,
      timestamp,
      velocity: command,
      normalized: clampObject(axes),
      activeKeys,
      gamepad: gamepadSummary(gamepad)
    };
  }

  // emergencyStopFrame - 生成急停指令帧（切换到关节绝对位置模式，读取当前关节角度下发一次）
  emergencyStopFrame(currentJoints = null) {
    const count = this.jointCount();
    const frame = {
      type: "estop",
      mode: "joint_abs",
      robotType: this.robotType,
      timestamp: Date.now()
    };
    if (Array.isArray(currentJoints) && currentJoints.length >= count) {
      const values = currentJoints.slice(0, count).map(Number);
      if (values.every((value) => Number.isFinite(value))) {
        frame.target = values;
        frame.joints = values;
      }
    }
    return frame;
  }

  // modeFrame - 生成模式切换通知帧
  modeFrame(mode) {
    return {
      type: "mode",
      mode,
      robotType: this.robotType,
      timestamp: Date.now()
    };
  }

  // getActiveKeys - 获取当前活跃按键集合
  // 锁定或非速度模式下返回空集合
  getActiveKeys() {
    if (this.locked || !VELOCITY_MODES.has(this.mode)) {
      return new Set();
    }
    return new Set(this.pressed);
  }

  // getInputStatus - 获取输入状态的文字描述，用于UI显示
  getInputStatus() {
    if (this.locked) {
      return "急停锁定，键盘和手柄输入已暂停";
    }
    if (!VELOCITY_MODES.has(this.mode)) {
      return "当前模式不使用键盘/手柄持续速度控制";
    }
    const gamepad = this.getPrimaryGamepad();
    if (gamepad) {
      return `键盘待命，手柄已连接: ${gamepad.id}`;
    }
    return "键盘待命，未检测到手柄";
  }

  // handleKeyDown - 处理键盘按下事件
  handleKeyDown(event) {
    // 锁定、非速度模式、键盘通道关闭、焦点在可编辑元素时忽略按键
    if (this.locked || !VELOCITY_MODES.has(this.mode) || !this.enabled.keyboard || isEditableTarget(event.target)) {
      return;
    }
    // 规范化按键名称（单字符转小写）
    const key = normalizeKey(event.key);
    // 检查按键是否在当前模式的映射表中
    if (!this.isMappedKey(key)) {
      return;
    }
    // 阻止默认行为（如方向键滚动页面）
    event.preventDefault();
    // 如果按键尚未记录，添加到集合并通知UI
    if (!this.pressed.has(key)) {
      this.pressed.add(key);
      this.emitActivity();
    }
  }

  // handleKeyUp - 处理键盘释放事件
  handleKeyUp(event) {
    // 锁定、非速度模式或键盘通道关闭时忽略
    if (this.locked || !VELOCITY_MODES.has(this.mode) || !this.enabled.keyboard) {
      return;
    }
    const key = normalizeKey(event.key);
    // 如果按键在集合中，移除并通知UI
    if (this.pressed.delete(key)) {
      // 仅在焦点不在可编辑元素时阻止默认行为
      if (!isEditableTarget(event.target)) {
        event.preventDefault();
      }
      this.emitActivity();
    }
  }

  // isMappedKey - 检查按键是否在任何控制模式的映射表中
  isMappedKey(key) {
    return ["cartesian", "joint", "elbow"].some((mode) => Boolean(this.config.keyboard?.[mode]?.[key]));
  }

  // applyKeyboardAxes - 将键盘输入应用到轴值对象
  // axes: 轴值对象，mode: 键盘映射模式名
  applyKeyboardAxes(axes, mode) {
    const mapping = this.config.keyboard?.[mode] || {};
    // 遍历所有按下的按键
    for (const key of this.pressed) {
      const item = mapping[key];
      // 跳过未映射、不匹配当前机械臂类型、或轴名不在目标对象中的按键
      if (!item || !this.mappingMatchesRobot(item) || !(item.axis in axes)) {
        continue;
      }
      // 累加轴值（同一轴多个按键可叠加）
      axes[item.axis] += item.value;
    }
  }

  // applyKeyboardJoint - 将键盘输入应用到关节速度数组
  applyKeyboardJoint(velocities) {
    const mapping = this.config.keyboard?.joint || {};
    for (const key of this.pressed) {
      const item = mapping[key];
      if (!item || !this.mappingMatchesRobot(item)) {
        continue;
      }
      // 解析关节索引（支持数字和"last"/"penultimate"别名）
      const index = this.resolveJointIndex(item.joint);
      if (index >= 0 && index < velocities.length) {
        velocities[index] += item.value;
      }
    }
  }

  // applyGamepadAxes - 将手柄输入应用到轴值对象
  applyGamepadAxes(axes, gamepad) {
    if (!gamepad) {
      return; // 无手柄时跳过
    }
    const deadZone = this.config.gamepad?.deadZone ?? 0.18; // 死区阈值
    // 处理摇杆轴映射
    for (const item of Object.values(this.config.gamepad?.axes || {})) {
      // 跳过不在目标轴对象中或不允许的轴
      if (!(item.target in axes) || !this.axisAllowed(item.target)) {
        continue;
      }
      // 读取摇杆值，应用死区和缩放
      const value = applyDeadZone(gamepad.axes[item.index] ?? 0, deadZone) * (item.scale ?? 1);
      axes[item.target] += value;
    }
    // 处理按钮映射
    for (const item of Object.values(this.config.gamepad?.buttons || {})) {
      if (!(item.target in axes) || !this.axisAllowed(item.target)) {
        continue;
      }
      const button = gamepad.buttons[item.index];
      // 判断按钮是否按下（pressed属性或value超过死区）
      const pressed = button?.pressed || (button?.value ?? 0) > deadZone;
      if (pressed) {
        // 按钮值乘以映射值（模拟触发器可提供0-1的渐变值）
        axes[item.target] += item.value * Math.max(button?.value ?? 1, 1);
      }
    }
  }

  // applyGamepadJoint - 将手柄输入映射到关节速度数组
  // 先将手柄输入映射到笛卡尔轴，再转换到关节索引
  applyGamepadJoint(velocities, gamepad) {
    if (!gamepad) {
      return;
    }
    // 先用手柄轴映射计算笛卡尔值
    const axes = zeroAxes(CARTESIAN_AXES);
    this.applyGamepadAxes(axes, gamepad);
    // 定义笛卡尔轴到关节索引的映射
    const targetToJoint = {
      x: 0,                                    // X轴 → 关节0
      y: 1,                                    // Y轴 → 关节1
      z: 2,                                    // Z轴 → 关节2
      pitch: this.robotType === "7" ? 3 : -1,  // 俯仰 → 关节3（仅7功能）
      yaw: this.robotType === "7" ? 4 : -1,    // 偏航 → 关节4（仅7功能）
      roll: this.resolveJointIndex("penultimate"), // 翻滚 → 倒数第二关节
      gripper: this.resolveJointIndex("last")      // 夹爪 → 最后一个关节
    };
    // 将笛卡尔值映射到对应关节
    for (const [target, value] of Object.entries(axes)) {
      const index = targetToJoint[target];
      if (index >= 0 && index < velocities.length) {
        velocities[index] += value;
      }
    }
  }

  // mappingMatchesRobot - 检查映射项是否匹配当前机械臂类型
  // 如果映射项指定了robot属性，则必须与当前类型一致
  mappingMatchesRobot(item) {
    return !item.robot || String(item.robot) === this.robotType;
  }

  // axisAllowed - 检查轴名是否在当前机械臂类型下可用
  // 5功能机械臂不支持pitch和yaw轴
  axisAllowed(axis) {
    if (this.robotType === "7") {
      return true; // 7功能支持所有轴
    }
    return axis !== "pitch" && axis !== "yaw";
  }

  // resolveJointIndex - 解析关节索引
  // 支持数字索引和"last"（最后一个关节）、"penultimate"（倒数第二个）别名
  resolveJointIndex(value) {
    const count = this.jointCount();
    if (value === "last") {
      return count - 1; // 最后一个关节
    }
    if (value === "penultimate") {
      return Math.max(0, count - 2); // 倒数第二个关节
    }
    return Number(value); // 数字索引
  }

  // jointCount - 获取当前机械臂的关节数量
  jointCount() {
    return this.robotType === "7" ? 7 : 5;
  }

  // pollGamepad - 轮询手柄状态（使用requestAnimationFrame实现低延迟检测）
  pollGamepad() {
    if (!this.polling) {
      return; // 停止轮询
    }
    // 锁定或非速度模式下跳过手柄检测但继续轮询
    if (this.locked || !VELOCITY_MODES.has(this.mode)) {
      requestAnimationFrame(() => this.pollGamepad());
      return;
    }
    // 检测手柄连接/断开变化
    const gamepad = this.getPrimaryGamepad();
    const name = gamepad?.id || "";
    if (name !== this.lastGamepadName) {
      // 手柄名称变化，通知UI更新
      this.lastGamepadName = name;
      this.emitActivity();
    }
    // 继续下一帧轮询
    requestAnimationFrame(() => this.pollGamepad());
  }

  // getPrimaryGamepad - 获取首选游戏手柄
  // 返回第一个已连接的手柄，无手柄时返回null
  getPrimaryGamepad() {
    if (this.locked || !VELOCITY_MODES.has(this.mode)) {
      return null;
    }
    if (!navigator.getGamepads) {
      return null; // 浏览器不支持Gamepad API
    }
    // 从手柄列表中找到第一个非空的手柄
    return [...navigator.getGamepads()].find(Boolean) || null;
  }

  // emitActivity - 派发activity自定义事件，通知UI输入状态变化
  emitActivity() {
    this.dispatchEvent(new CustomEvent("activity", {
      detail: {
        activeKeys: this.getActiveKeys(), // 当前活跃按键
        status: this.getInputStatus()     // 输入状态文字描述
      }
    }));
  }
}

// ============================================================================
// 按键映射表生成函数 - 用于UI显示按键提示
// ============================================================================

// keymapFor - 根据机械臂类型和控制模式生成按键映射表
// 返回用于UI渲染的映射数组，非速度模式下返回空数组
export function keymapFor(robotType, mode, activeKeys = new Set()) {
  if (!VELOCITY_MODES.has(mode)) {
    return [];
  }
  const isSeven = String(robotType) === "7";
  // 根据模式选择对应的映射生成函数
  const items = mode === "joint_vel"
    ? jointKeymap(isSeven)
    : mode === "elbow_vel"
      ? elbowKeymap()
      : cartesianKeymap(isSeven);

  // 为每个按键标记是否当前活跃（按下状态）
  return items.map((item) => ({
    ...item,
    keys: item.keys.map((key) => ({
      ...key,
      active: activeKeys.has(key.key) // 标记按键是否被按下
    }))
  }));
}

// cartesianKeymap - 生成笛卡尔模式的按键映射表
function cartesianKeymap(isSeven) {
  const base = [
    keyGroup("x轴", ["-", "q", "Q"], ["+", "e", "E"]),
    keyGroup("y轴", ["-", "a", "A"], ["+", "d", "D"]),
    keyGroup("z轴", ["-", "s", "S"], ["+", "w", "W"]),
    keyGroup("roll", ["-", "ArrowLeft", "←"], ["+", "ArrowRight", "→"])
  ];
  // 7功能机械臂额外支持pitch和yaw
  if (isSeven) {
    base.push(
      keyGroup("pitch", ["-", "k", "K"], ["+", "i", "I"]),
      keyGroup("yaw", ["-", "j", "J"], ["+", "l", "L"])
    );
  }
  base.push(keyGroup("夹爪", ["松开", "ArrowDown", "↓"], ["夹紧", "ArrowUp", "↑"]));
  return base;
}

// jointKeymap - 生成关节模式的按键映射表
function jointKeymap(isSeven) {
  if (isSeven) {
    // 7功能：7个关节
    return [
      keyGroup("Joint1", ["-", "s", "S"], ["+", "w", "W"]),
      keyGroup("Joint2", ["-", "a", "A"], ["+", "d", "D"]),
      keyGroup("Joint3", ["-", "q", "Q"], ["+", "e", "E"]),
      keyGroup("Joint4", ["-", "k", "K"], ["+", "i", "I"]),
      keyGroup("Joint5", ["-", "j", "J"], ["+", "l", "L"]),
      keyGroup("Joint6", ["-", "ArrowLeft", "←"], ["+", "ArrowRight", "→"]),
      keyGroup("Joint7", ["-", "ArrowDown", "↓"], ["+", "ArrowUp", "↑"])
    ];
  }
  // 5功能：5个关节
  return [
    keyGroup("Joint1", ["-", "s", "S"], ["+", "w", "W"]),
    keyGroup("Joint2", ["-", "a", "A"], ["+", "d", "D"]),
    keyGroup("Joint3", ["-", "q", "Q"], ["+", "e", "E"]),
    keyGroup("Joint4", ["-", "ArrowLeft", "←"], ["+", "ArrowRight", "→"]),
    keyGroup("Joint5", ["-", "ArrowDown", "↓"], ["+", "ArrowUp", "↑"])
  ];
}

// elbowKeymap - 生成肘部模式的按键映射表
function elbowKeymap() {
  return [
    keyGroup("肘部x", ["-", "s", "S"], ["+", "w", "W"]),
    keyGroup("肘部y", ["-", "a", "A"], ["+", "d", "D"]),
    keyGroup("肘部z", ["-", "q", "Q"], ["+", "e", "E"])
  ];
}

// keyGroup - 创建一个按键组（包含标签和正/反两个方向按键段）
function keyGroup(label, first, second) {
  return {
    label,                       // 组标签（如"x轴"、"Joint1"）
    keys: [keySegment(first), keySegment(second)] // 两个方向的按键段
  };
}

// keySegment - 创建一个按键段描述
// [label, key, text] => { label: 方向标签, key: 按键名, text: 显示文本 }
function keySegment([label, key, text]) {
  return { label, key, text };
}

// ============================================================================
// 工具函数
// ============================================================================

// normalizeKey - 规范化按键名称，单字符转小写以统一处理
function normalizeKey(key) {
  return key.length === 1 ? key.toLowerCase() : key;
}

// isEditableTarget - 检查目标元素是否为可编辑元素（输入框、文本域等）
// 在可编辑元素中按键不应触发机械臂控制
function isEditableTarget(target) {
  if (!(target instanceof Element)) {
    return false;
  }
  const tagName = target.tagName.toLowerCase();
  return target.isContentEditable
    || tagName === "input"
    || tagName === "textarea"
    || tagName === "select"
    || Boolean(target.closest("[contenteditable='true']"));
}

// zeroAxes - 创建一个所有轴值初始化为0的对象
function zeroAxes(names) {
  return Object.fromEntries(names.map((name) => [name, 0]));
}

// clampObject - 将对象中所有值限幅到[-1, 1]范围
function clampObject(object) {
  return Object.fromEntries(Object.entries(object).map(([key, value]) => [key, clamp(value, -1, 1)]));
}

// applyDeadZone - 应用死区：值在死区范围内返回0，否则返回原值
// 用于消除手柄摇杆的漂移噪声
function applyDeadZone(value, deadZone) {
  if (Math.abs(value) < deadZone) {
    return 0;
  }
  return value;
}

// gamepadSummary - 生成手柄摘要信息（id和索引），无手柄时返回null
function gamepadSummary(gamepad) {
  if (!gamepad) {
    return null;
  }
  return {
    id: gamepad.id,       // 手柄标识字符串
    index: gamepad.index  // 手柄在GamepadList中的索引
  };
}

// clamp - 数值限幅函数，将value限制在[min, max]范围内
function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}
