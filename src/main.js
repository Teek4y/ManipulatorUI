// ============================================================================
// main.js - 机械臂控制UI主入口模块
// ============================================================================
// 本模块是整个机械臂控制界面的核心，负责初始化所有子系统、绑定UI事件、
// 管理URDF模型加载/渲染、WebSocket通信、轨迹执行、急停控制等主要功能。
// ============================================================================

// 导入各子模块
import { buildWebSocketUrl, loadConfigFromUrl, mergeConfig } from "./config.js";
import { InputController, keymapFor } from "./control.js";
import { collectRobotFolder, createStaticAssetResolver } from "./meshAssets.js";
import { WebSocketChannel, parseStateFrame } from "./network.js";
import { RobotCanvasRenderer } from "./renderer.js";
import { SAMPLE_URDFS } from "./sampleUrdfs.js";
import {
  expectedTrajectoryJointCount,
  listTrajectoryFiles,
  loadTrajectoryFile,
  saveTrajectoryFile,
  serializeTrajectoryRecording,
  trajectoryPointReached
} from "./trajectory.js";
import { buildKinematicScene, parseUrdf } from "./urdf.js";
import { VideoPreview } from "./video.js";

// elements - 缓存所有UI DOM元素的引用，避免重复查询
const elements = {
  runtimeStatus: byId("runtimeStatus"),         // 运行状态栏
  inputDeviceStatus: byId("inputDeviceStatus"), // 输入设备连接状态（Sigma.7 / Omni）
  robotType: byId("robotType"),                 // 机械臂类型选择器
  baseOrientation: byId("baseOrientation"),     // 基座朝向选择器
  loadBundledUrdf: byId("loadBundledUrdf"),     // 加载内置URDF按钮
  pickUrdfFolder: byId("pickUrdfFolder"),       // 选择URDF文件夹按钮
  pickUrdfFile: byId("pickUrdfFile"),           // 选择URDF文件按钮
  pickConfigFile: byId("pickConfigFile"),       // 选择配置文件按钮
  urdfFileInput: byId("urdfFileInput"),         // URDF文件隐藏输入框
  configFileInput: byId("configFileInput"),     // 配置文件隐藏输入框
  videoUrl: byId("videoUrl"),                   // 视频URL输入框
  videoTransport: byId("videoTransport"),       // 视频传输方式选择器
  openVideo: byId("openVideo"),                 // 打开视频按钮
  rotateVideo: byId("rotateVideo"),             // 旋转视频按钮
  flipVideoH: byId("flipVideoH"),               // 水平翻转按钮
  flipVideoV: byId("flipVideoV"),               // 垂直翻转按钮
  videoStatus: byId("videoStatus"),             // 视频状态显示
  videoStage: byId("videoStage"),               // 视频舞台容器
  videoPreview: byId("videoPreview"),           // 视频预览元素
  mjpegPreview: byId("mjpegPreview"),           // MJPEG图片预览元素
  robotCanvas: byId("robotCanvas"),             // 3D机器人渲染画布
  resetCamera: byId("resetCamera"),             // 重置相机按钮
  toggleSimulation: byId("toggleSimulation"),   // 切换模拟状态按钮
  urdfStatus: byId("urdfStatus"),               // URDF加载状态显示
  modelName: byId("modelName"),                 // 模型名称显示
  jointCount: byId("jointCount"),               // 关节数量显示
  controlStatus: byId("controlStatus"),         // 控制通道状态显示
  gatewayIp: byId("gatewayIp"),                 // 网关IP输入（状态/控制共用）
  gatewayPort: byId("gatewayPort"),             // 网关端口输入（状态/控制共用）
  connectState: byId("connectState"),           // 连接/断开状态通道按钮
  connectCommand: byId("connectCommand"),       // 连接/断开控制通道按钮
  sendRate: byId("sendRate"),                   // 发送频率输入
  speedControlBar: byId("speedControlBar"),     // 速度参数栏
  linearSpeedField: byId("linearSpeedField"),   // 平移速度字段容器
  linearSpeed: byId("linearSpeed"),             // 平移速度输入框
  angularSpeedField: byId("angularSpeedField"), // 姿态速度字段容器
  angularSpeed: byId("angularSpeed"),           // 姿态速度输入框
  jointSpeedField: byId("jointSpeedField"),     // 关节速度字段容器
  jointSpeed: byId("jointSpeed"),               // 关节速度输入框
  absTargetPanel: byId("absTargetPanel"),       // 绝对位置输入面板
  absTargetTitle: byId("absTargetTitle"),       // 绝对位置面板标题
  absTargetHint: byId("absTargetHint"),         // 绝对位置提示文案
  absTargetInputs: byId("absTargetInputs"),     // 绝对位置输入框容器
  sendAbsTarget: byId("sendAbsTarget"),         // 发送绝对目标按钮
  fillAbsTarget: byId("fillAbsTarget"),         // 填入当前状态按钮
  clearAbsTarget: byId("clearAbsTarget"),       // 清空输入按钮
  absTargetStatus: byId("absTargetStatus"),     // 绝对目标发送状态
  jointTelemetry: byId("jointTelemetry"),       // 关节遥测显示容器
  endEffectorPoseReadout: byId("endEffectorPoseReadout"), // 末端位姿读数容器
  badgePose: byId("badgePose"),                 // 位姿反馈徽标
  badgeWrench: byId("badgeWrench"),             // 力反馈徽标
  keymapGrid: byId("keymapGrid"),               // 按键映射网格
  trajectoryPanel: byId("trajectoryPanel"),     // 轨迹控制面板
  trajectoryFolderLabel: byId("trajectoryFolderLabel"), // 轨迹目录标签
  trajectoryFile: byId("trajectoryFile"),       // 轨迹文件选择器
  trajectoryTolerance: byId("trajectoryTolerance"), // 轨迹到位容差输入
  refreshTrajectory: byId("refreshTrajectory"), // 刷新轨迹文件列表按钮
  loadTrajectory: byId("loadTrajectory"),       // 加载轨迹按钮
  previewTrajectory: byId("previewTrajectory"), // 预览轨迹按钮
  clearTrajectoryPreview: byId("clearTrajectoryPreview"), // 清除预览按钮
  startTrajectory: byId("startTrajectory"),     // 启动轨迹执行按钮
  stopTrajectory: byId("stopTrajectory"),       // 停止轨迹执行按钮
  trajectoryStatus: byId("trajectoryStatus"),   // 轨迹状态显示
  trajectoryStartPose: byId("trajectoryStartPose"), // 轨迹起始姿态显示
  trajectoryRecordName: byId("trajectoryRecordName"), // 录制轨迹文件名
  trajectoryRecordInterval: byId("trajectoryRecordInterval"), // 录制采样间隔
  startTrajectoryRecord: byId("startTrajectoryRecord"), // 开始录制按钮
  stopTrajectoryRecord: byId("stopTrajectoryRecord"), // 停止录制按钮
  saveTrajectoryRecord: byId("saveTrajectoryRecord"), // 保存录制按钮
  trajectoryRecordStatus: byId("trajectoryRecordStatus"), // 录制状态显示
  inputStatus: byId("inputStatus"),             // 输入状态显示
  hapticReadout: byId("hapticReadout"),         // 主端设备实时坐标读数容器
  lastCommand: byId("lastCommand"),             // 最后发送指令显示
  emergencyStop: byId("emergencyStop")          // 急停按钮
};

// ---- 全局状态变量 ----
let config;                   // 当前配置对象
let robot = null;             // 当前加载的URDF机器人模型
let scene = null;             // 当前运动学场景数据
let jointValues = [];         // 当前反馈关节位置，单位：度
let jointCurrents = [];       // 当前反馈关节电流
let endEffectorPose = null;   // 当前反馈末端位姿
let hasEndEffectorPose = false; // 是否存在有效末端位姿
let robotWrench = null;       // 当前反馈末端力/力矩
let hasWrench = false;        // 是否存在有效 wrench
let hasGripperForce = false;  // 是否存在有效夹持力
let gripperForce = 0;         // 夹持力数值
let gripperStatus = 0;        // 夹爪状态
let controlMode = "carte_vel"; // 当前控制模式（6种之一）
let commandTimer = null;      // 控制指令发送定时器
let simulationTimer = null;   // 模拟状态定时器
let stateRenderTimer = null;  // 状态渲染定时器
let stateRenderRaf = 0;       // 状态渲染requestAnimationFrame ID
let lastStateRenderAt = 0;    // 上次状态渲染时间戳
let lastCommandViewAt = 0;    // 上次指令帧UI更新时间戳
let lastStateAt = 0;          // 上次收到状态反馈的时间戳
let activeAssetResolver = null; // 当前活跃的资源解析器
let emergencyLocked = false;  // 急停锁定状态
let sigma7Connected = false;  // Sigma.7控制台连接状态
let omniConnected = false;    // Omni 位置报文接收状态
let inputSource = "keyboard"; // 当前手动输入源：keyboard / gamepad / sigma7 / omni
let robotSwitchSeq = 0;       // 并发切换机械臂类型的防抖序号
let switchingRobotTo = null;  // 正在自动切换的目标机械臂型号
let pendingEngage = null;     // 在途增量激活请求 { engaged, at }，防止旧 haptic_state 闪回覆盖
let lastEngageStateSeq = 0;   // 最近一次 /command haptic_engage 回执的网关 stateSeq
let lastHapticStateSeq = 0;   // 最近一次 /state haptic_state 推送的网关 stateSeq

function createEmptyRelative() {
  return { x: 0, y: 0, z: 0, alpha: 0, beta: 0, gamma: 0, roll: 0 };
}

function computeRelativePose(absolute, zero) {
  const zeroRoll = Number.isFinite(Number(zero.roll)) ? Number(zero.roll) : (Number(zero.alpha) || 0);
  return {
    x: absolute.x - zero.x,
    y: absolute.y - zero.y,
    z: absolute.z - zero.z,
    alpha: absolute.alpha - (Number(zero.alpha) || 0),
    beta: absolute.beta - (Number(zero.beta) || 0),
    gamma: absolute.gamma - (Number(zero.gamma) || 0),
    roll: absolute.roll - zeroRoll
  };
}

// 主端设备实时状态（由网关 haptic_state 帧驱动）
const hapticState = {
  source: "",        // 网关当前认定的主端设备
  mode: "carte_vel", // 当前模式
  engaged: false,    // 是否已按下激活键（空格）
  connected: false,  // 设备是否在实时送数
  zero: null,        // 激活瞬间零点 { x, y, z, alpha, beta, gamma, roll }
  absolute: { x: 0, y: 0, z: 0, alpha: 0, beta: 0, gamma: 0, roll: 0, gripper: 0 },
  relative: createEmptyRelative(),
  roll: 0,
  gripper: 0,
  forceTarget: ""    // 网关当前力帧目标
};

function createEmptyDeviceSnapshot() {
  return {
    connected: false,
    absolute: { x: 0, y: 0, z: 0, alpha: 0, beta: 0, gamma: 0, roll: 0, gripper: 0 },
    relative: createEmptyRelative()
  };
}

// 按主端设备分别缓存最新位置（即使网关当前 source 仍停留在 keyboard 也保持实时更新）
const hapticDevices = {
  sigma7: createEmptyDeviceSnapshot(),
  omni: createEmptyDeviceSnapshot()
};

// 主端设备（由网关生成控制帧）
const HAPTIC_SOURCES = new Set(["sigma7", "omni"]);
// 速度控制模式集合
const VELOCITY_MODES = new Set(["joint_vel", "carte_vel", "elbow_vel"]);
// 各控制模式允许的输入设备矩阵（严格对齐 protocal.md）
const MODE_ALLOWED_SOURCES = {
  joint_abs: ["keyboard"],
  joint_vel: ["keyboard"],
  carte_abs: ["keyboard"],
  carte_vel: ["keyboard", "gamepad", "sigma7", "omni"],
  carte_inc: ["sigma7", "omni"],
  elbow_vel: ["keyboard"]
};
// 控制模式中文名称
const MODE_LABELS = {
  joint_abs: "关节绝对",
  joint_vel: "关节速度",
  carte_abs: "末端绝对",
  carte_vel: "末端速度",
  carte_inc: "末端增量",
  elbow_vel: "肘部速度"
};
// 各输入源的中文名称
const INPUT_SOURCE_LABELS = { keyboard: "键盘", gamepad: "手柄", sigma7: "Sigma.7", omni: "Omni" };

// trajectoryState - 轨迹执行状态对象
const trajectoryState = {
  files: [],          // 可用轨迹文件列表
  data: null,         // 当前加载的轨迹数据
  running: false,     // 是否正在执行轨迹
  waiting: false,     // 是否正在等待到位反馈
  currentIndex: 0,    // 当前执行的轨迹点索引
  lastSentAt: 0       // 上次发送轨迹点的时间戳
};

const trajectoryRecordState = {
  recording: false,
  samples: [],
  jointNames: [],
  lastSampleAt: 0
};

// ---- 核心子系统实例 ----
const renderer = new RobotCanvasRenderer(elements.robotCanvas); // 3D渲染器
const stateChannel = new WebSocketChannel("state");   // 状态反馈通道
const commandChannel = new WebSocketChannel("command"); // 控制指令通道
let inputController;  // 输入控制器（在init中创建）
let videoPreview;     // 视频预览（在init中创建）

// 入口点：初始化整个应用
init();

// init - 异步初始化函数，加载配置、创建控制器、绑定事件、加载模型
async function init() {
  // 从URL加载配置（与默认配置合并）
  config = await loadConfigFromUrl();
  // 创建输入控制器
  inputController = new InputController(config);
  // 创建视频预览管理器
  videoPreview = new VideoPreview({
    video: elements.videoPreview,
    image: elements.mjpegPreview,
    stage: elements.videoStage,
    status: elements.videoStatus
  }, config);

  // 将配置值填入UI输入框
  applyConfigToInputs();
  // 绑定所有UI事件监听
  bindEvents();
  // 更新急停按钮UI状态
  updateEmergencyStopUi();
  // 启动输入控制器
  inputController.start();
  // 设置初始机械臂类型
  inputController.setRobotType(elements.robotType.value);
  updateModeAvailability();
  // 设置初始控制模式（静默，不发送模式帧）
  setMode("carte_vel", { silent: true });
  // 初始化输入设备切换（默认键盘）
  updateSourceTabs();
  updateInputStatus();
  renderAbsTargetInputs();
  renderPoseTelemetry();
  // 刷新轨迹文件列表
  await refreshTrajectoryFiles();
  // 加载内置URDF模型
  await loadBundledUrdf();
  // 启动控制指令发送循环
  restartCommandLoop();
  // 更新运行状态显示
  updateRuntimeStatus();
}

// handleRobotTypeChange - 机械臂类型切换统一入口（顶部手动切换或反馈帧自动切换）
async function handleRobotTypeChange({ fromFeedback = false } = {}) {
  const seq = ++robotSwitchSeq;
  const type = elements.robotType.value;
  stopTrajectoryExecution(fromFeedback ? "收到反馈自动切换机械臂，轨迹已停止" : "机械臂类型已切换，轨迹已停止");
  resetTrajectoryRecording("机械臂类型已切换，请重新录制");
  trajectoryState.data = null;
  clearTrajectoryStartPose();
  renderer.clearTrajectoryPreview();
  endEffectorPose = null;
  hasEndEffectorPose = false;
  robotWrench = null;
  hasWrench = false;
  hasGripperForce = false;
  gripperForce = 0;

  inputController.setRobotType(type);
  updateModeAvailability();
  renderAbsTargetInputs();
  renderPoseTelemetry();
  sendInputSourceFrame();
  await refreshTrajectoryFiles();
  if (seq !== robotSwitchSeq) {
    return;
  }
  await loadBundledUrdf();
  if (seq !== robotSwitchSeq) {
    return;
  }
  renderKeymap();
  restartCommandLoop();
}

// bindEvents - 绑定所有UI事件监听器
function bindEvents() {
  // 机械臂类型切换：重新加载URDF、刷新对应arm目录轨迹、更新按键映射与绝对输入表单
  elements.robotType.addEventListener("change", () => {
    handleRobotTypeChange({ fromFeedback: false });
  });

  // 基座朝向切换：重新构建运动学场景并适配视口
  elements.baseOrientation.addEventListener("change", () => {
    updateScene({ fit: true });
    if (trajectoryState.data) {
      previewSelectedTrajectory();
    }
  });
  // 加载内置URDF按钮
  elements.loadBundledUrdf.addEventListener("click", () => loadBundledUrdf());
  // 选择URDF文件夹按钮
  elements.pickUrdfFolder.addEventListener("click", () => pickUrdfFolder());
  // 选择URDF文件按钮（触发隐藏文件输入框）
  elements.pickUrdfFile.addEventListener("click", () => elements.urdfFileInput.click());
  // 选择配置文件按钮（触发隐藏文件输入框）
  elements.pickConfigFile.addEventListener("click", () => elements.configFileInput.click());
  // URDF文件选择变更
  elements.urdfFileInput.addEventListener("change", (event) => loadSelectedUrdfFile(event.target.files?.[0]));
  // 配置文件选择变更
  elements.configFileInput.addEventListener("change", (event) => loadSelectedConfigFile(event.target.files?.[0]));

  // 打开视频按钮
  elements.openVideo.addEventListener("click", () => {
    videoPreview.open(elements.videoUrl.value, elements.videoTransport.value);
  });
  // 旋转视频按钮
  elements.rotateVideo.addEventListener("click", () => {
    videoPreview.rotateClockwise();
  });
  // 水平/垂直翻转按钮
  elements.flipVideoH.addEventListener("click", () => {
    const active = videoPreview.toggleFlipHorizontal();
    elements.flipVideoH.classList.toggle("active", active);
    elements.flipVideoH.setAttribute("aria-pressed", String(active));
  });
  elements.flipVideoV.addEventListener("click", () => {
    const active = videoPreview.toggleFlipVertical();
    elements.flipVideoV.classList.toggle("active", active);
    elements.flipVideoV.setAttribute("aria-pressed", String(active));
  });
  // 视频URL输入框回车键打开视频
  elements.videoUrl.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      videoPreview.open(elements.videoUrl.value, elements.videoTransport.value);
    }
  });

  // 重置3D相机视角
  elements.resetCamera.addEventListener("click", () => renderer.resetCamera());
  // 切换模拟状态
  elements.toggleSimulation.addEventListener("click", () => toggleSimulation());
  // 相机投影模式按钮组
  document.querySelectorAll("[data-camera]").forEach((button) => {
    button.addEventListener("click", () => setCameraProjection(button.dataset.camera));
  });

  // 控制模式切换按钮组
  document.querySelectorAll(".mode-switch button").forEach((button) => {
    button.addEventListener("click", () => setMode(button.dataset.mode));
  });

  // 连接/断开状态通道
  elements.connectState.addEventListener("click", () => toggleChannel(stateChannel, "state"));
  // 连接/断开控制通道
  elements.connectCommand.addEventListener("click", () => toggleChannel(commandChannel, "command"));
  // 发送频率变更：重启指令循环
  elements.sendRate.addEventListener("change", () => restartCommandLoop());
  // 速度输入变更：同步给网关
  elements.linearSpeed.addEventListener("change", () => sendTuningFrame());
  elements.angularSpeed.addEventListener("change", () => sendTuningFrame());
  elements.jointSpeed.addEventListener("change", () => sendTuningFrame());
  // 绝对目标位置面板操作
  elements.sendAbsTarget.addEventListener("click", () => sendAbsoluteTarget());
  elements.fillAbsTarget.addEventListener("click", () => fillAbsTargetsFromFeedback());
  elements.clearAbsTarget.addEventListener("click", () => clearAbsTargets());
  // 输入设备切换：四个胶囊按钮互斥（键盘 / 手柄 / Sigma.7 / Omni）
  document.querySelectorAll(".input-source-tab").forEach((button) => {
    button.addEventListener("click", () => setInputSource(button.dataset.source));
  });
  // 增量映射/Omni速度激活键：空格按下瞬间标定零点，松开即发送停车帧
  window.addEventListener("keydown", (event) => {
    if (event.code !== "Space" || isTypingTarget(event.target)) {
      return;
    }
    if (!HAPTIC_SOURCES.has(inputSource) || !canSpaceEngage()) {
      return;
    }
    // 无论是否 repeat 都阻止默认行为并清除按钮焦点，防止长按/松开空格触发聚焦按钮点击（如断开控制通道）
    event.preventDefault();
    if (document.activeElement instanceof HTMLButtonElement) {
      document.activeElement.blur();
    }
    if (event.repeat) {
      return;
    }
    engageHaptic(true);
  });
  window.addEventListener("keyup", (event) => {
    if (event.code !== "Space" || isTypingTarget(event.target)) {
      return;
    }
    if (!HAPTIC_SOURCES.has(inputSource)) {
      return;
    }
    if (!canSpaceEngage() && !hapticState.engaged) {
      return;
    }
    event.preventDefault();
    if (document.activeElement instanceof HTMLButtonElement) {
      document.activeElement.blur();
    }
    engageHaptic(false);
  });
  // 窗口失焦时主动松手，避免按住空格切窗口后从端持续运动
  window.addEventListener("blur", () => {
    if (HAPTIC_SOURCES.has(inputSource) && hapticState.engaged) {
      engageHaptic(false);
    }
  });
  // 刷新轨迹文件列表
  elements.refreshTrajectory.addEventListener("click", () => refreshTrajectoryFiles());
  // 加载轨迹按钮
  elements.loadTrajectory.addEventListener("click", () => loadSelectedTrajectory());
  // 预览/重播轨迹按钮
  elements.previewTrajectory.addEventListener("click", () => {
    if (trajectoryState.data) {
      previewSelectedTrajectory();
    } else {
      elements.trajectoryStatus.textContent = "请先读取轨迹文件";
    }
  });
  // 清除轨迹预览按钮
  elements.clearTrajectoryPreview.addEventListener("click", () => {
    renderer.clearTrajectoryPreview();
  });
  // 轨迹文件选择变更：自动加载并预览
  elements.trajectoryFile.addEventListener("change", () => loadSelectedTrajectory());
  // 启动轨迹执行
  elements.startTrajectory.addEventListener("click", () => startTrajectoryExecution());
  // 停止轨迹执行
  elements.stopTrajectory.addEventListener("click", () => stopTrajectoryExecution("轨迹已停止"));
  elements.startTrajectoryRecord.addEventListener("click", () => startTrajectoryRecording());
  elements.stopTrajectoryRecord.addEventListener("click", () => stopTrajectoryRecording());
  elements.saveTrajectoryRecord.addEventListener("click", () => saveTrajectoryRecording());

  // 急停按钮
  elements.emergencyStop.addEventListener("click", () => toggleEmergencyStop());

  // 输入控制器活动事件：更新输入状态显示和按键映射高亮
  inputController.addEventListener("activity", (event) => {
    if (inputSource === "keyboard" || inputSource === "gamepad") {
      renderKeymap(event.detail.activeKeys);
      updateInputStatus();
    }
  });

  // WebSocket通道状态变更事件
  stateChannel.addEventListener("status", (event) => {
    updateChannelStatus();
    if (
      event.detail.state === "open"
      || event.detail.state === "closed"
      || event.detail.state === "error"
    ) {
      lastHapticStateSeq = 0;
      lastEngageStateSeq = 0;
    }
  });
  commandChannel.addEventListener("status", (event) => {
    updateChannelStatus();
    if (event.detail.state === "open") {
      lastEngageStateSeq = 0;
      lastHapticStateSeq = 0;
      sendInputSourceFrame();
      sendTuningFrame();
      if (hapticState.engaged && HAPTIC_SOURCES.has(inputSource) && canSpaceEngage()) {
        pendingEngage = { engaged: true, at: performance.now() };
        commandChannel.sendFrame({
          type: "haptic_engage",
          engaged: true,
          source: inputSource,
          mode: controlMode,
          robotType: elements.robotType.value
        });
      }
    } else if (event.detail.state === "closed" || event.detail.state === "error") {
      lastEngageStateSeq = 0;
      lastHapticStateSeq = 0;
      if (hapticState.engaged || pendingEngage || hapticState.zero) {
        hapticState.engaged = false;
        hapticState.zero = null;
        hapticState.relative = createEmptyRelative();
        pendingEngage = null;
        updateHapticReadout();
        renderKeymap();
        updateInputStatus();
      }
    }
  });
  // 状态通道收到消息：处理关节反馈
  stateChannel.addEventListener("message", async (event) => handleStateMessage(event.detail));
  // 控制通道收到消息：处理网关响应
  commandChannel.addEventListener("message", (event) => handleCommandMessage(event.detail));
}

// loadBundledUrdf - 加载内置（配置中指定的）URDF模型
async function loadBundledUrdf() {
  const type = elements.robotType.value; // 当前机械臂类型
  const robotConfig = config.robots?.[type] || {}; // 对应型号的配置
  const url = robotConfig.urdf || `robots/arm${type}.urdf`; // URDF文件路径
  const cacheKey = `${Date.now()}`; // 缓存破坏键，确保加载最新版本
  // 创建静态资源解析器（用于解析mesh文件路径）
  const assetResolver = robotConfig.assetRoot
    ? createStaticAssetResolver(robotConfig.assetRoot, robotConfig.packageName || "", { cacheKey })
    : null;
  elements.urdfStatus.textContent = `正在加载 ${url}`;

  try {
    // 请求URDF文件，禁用缓存
    const response = await fetch(appendCacheKey(url, cacheKey), { cache: "no-store" });
    if (!response.ok) {
      throw new Error(`HTTP ${response.status}`);
    }
    const text = await response.text();
    // 解析并加载URDF文本
    loadUrdfText(text, `默认URDF: ${url}`, assetResolver);
  } catch {
    // 加载失败时使用内置示例URDF
    loadUrdfText(SAMPLE_URDFS[type], `内置示例URDF: ${type}功能`, null);
  }
}

// appendCacheKey - 为URL添加缓存破坏查询参数
function appendCacheKey(url, cacheKey) {
  if (!cacheKey) {
    return url;
  }
  return `${url}${url.includes("?") ? "&" : "?"}_v=${encodeURIComponent(cacheKey)}`;
}

// loadUrdfText - 解析URDF文本并更新3D场景
function loadUrdfText(text, label, assetResolver = null) {
  try {
    // 设置当前活跃的资源解析器
    setActiveAssetResolver(assetResolver);
    // 解析URDF XML文本为机器人模型对象
    robot = parseUrdf(text);
    // 初始化反馈数组；反馈轴数按机械臂类型，URDF渲染只使用模型中实际可动关节
    const feedbackCount = expectedFeedbackJointCount();
    jointValues = new Array(feedbackCount).fill(0);
    jointCurrents = new Array(feedbackCount).fill(NaN);
    lastStateAt = 0;
    // 模型变更时停止轨迹执行
    stopTrajectoryExecution("模型已加载，请重新读取轨迹");
    resetTrajectoryRecording("模型已加载，请重新录制轨迹");
    trajectoryState.data = null;
    clearTrajectoryStartPose();
    renderer.clearTrajectoryPreview();
    // 更新UI状态
    elements.urdfStatus.textContent = label;
    elements.modelName.textContent = robot.name;
    elements.jointCount.textContent = `${robot.movableJoints.length} joints`;
    // 重建3D场景并适配视口
    updateScene({ fit: true });
    renderAbsTargetInputs();
    renderKeymap();
    updateRuntimeStatus();
  } catch (error) {
    elements.urdfStatus.textContent = error.message;
  }
}

// setActiveAssetResolver - 设置当前活跃的资源解析器
// 如果解析器变更，释放旧解析器资源并标记需要重建模型
function setActiveAssetResolver(resolver) {
  if (activeAssetResolver && activeAssetResolver !== resolver && typeof activeAssetResolver.dispose === "function") {
    activeAssetResolver.dispose(); // 释放旧解析器的ObjectURL等资源
  }
  activeAssetResolver = resolver;
  renderer.setAssetResolver(resolver);
}

// pickUrdfFolder - 通过文件夹选择器加载本地URDF模型
async function pickUrdfFolder() {
  // 检查浏览器是否支持文件夹选择API
  if (!window.showDirectoryPicker) {
    elements.urdfStatus.textContent = "当前浏览器不支持文件夹选择，请直接选择URDF文件";
    elements.urdfFileInput.click();
    return;
  }

  try {
    // 打开文件夹选择对话框
    const directory = await window.showDirectoryPicker();
    elements.urdfStatus.textContent = `正在扫描文件夹 ${directory.name}`;
    // 递归扫描文件夹，收集URDF和mesh文件
    const robotFolder = await collectRobotFolder(directory);
    if (!robotFolder.urdfEntry) {
      elements.urdfStatus.textContent = "文件夹内未找到URDF文件";
      return;
    }
    // 读取URDF文件内容
    const file = await robotFolder.urdfEntry.handle.getFile();
    const text = await file.text();
    loadUrdfText(
      text,
      `本地文件夹: ${robotFolder.directoryName} / ${robotFolder.urdfEntry.relativePath} / mesh ${robotFolder.meshEntries.length}个`,
      robotFolder.resolver
    );
  } catch (error) {
    // 用户取消选择时不显示错误
    if (error.name !== "AbortError") {
      elements.urdfStatus.textContent = "文件夹读取失败";
    }
  }
}

// loadSelectedUrdfFile - 加载用户选择的单个URDF文件（无mesh关联）
async function loadSelectedUrdfFile(file) {
  if (!file) {
    return;
  }
  try {
    const text = await file.text();
    loadUrdfText(text, `本地URDF: ${file.name}（未关联mesh文件夹）`, null);
  } catch {
    elements.urdfStatus.textContent = "URDF文件读取失败";
  } finally {
    elements.urdfFileInput.value = ""; // 重置文件输入框
  }
}

// loadSelectedConfigFile - 加载用户选择的配置文件并合并到当前配置
async function loadSelectedConfigFile(file) {
  if (!file) {
    return;
  }
  try {
    const patch = JSON.parse(await file.text());
    // 将外部配置作为补丁合并到当前配置
    config = mergeConfig(config, patch);
    // 更新各子系统的配置引用
    inputController.setConfig(config);
    videoPreview.setConfig(config);
    applyConfigToInputs();
    inputController.setRobotType(elements.robotType.value);
    updateModeAvailability();
    renderAbsTargetInputs();
    updateScene({ fit: false });
    renderKeymap();
    sendTuningFrame();
    restartCommandLoop();
    elements.runtimeStatus.textContent = "配置已加载";
  } catch {
    elements.runtimeStatus.textContent = "配置文件解析失败";
  } finally {
    elements.configFileInput.value = "";
  }
}

// updateScene - 根据当前URDF模型和关节值重建/更新3D场景
function updateScene(options = {}) {
  if (!robot) {
    return; // 未加载模型时不更新
  }
  const type = elements.robotType.value;
  const robotConfig = config.robots?.[type] || {};
  // 构建运动学场景（计算各连杆和关节的位姿）
  scene = buildKinematicScene(robot, jointValues, {
    jointSigns: robotConfig.jointSigns,     // 关节方向符号
    jointOffsets: robotConfig.jointOffsets, // 关节偏移量，单位：度
    jointUnits: "degree",                   // 从端反馈位置为角度，URDF渲染内部转弧度
    baseOrientation: elements.baseOrientation.value // 基座朝向
  });
  renderer.setAssetResolver(activeAssetResolver);
  renderer.setScene(scene, options); // 将场景数据传递给渲染器
  renderTelemetry(); // 更新关节遥测UI
  renderPoseTelemetry();
  updateAbsPlaceholders();
}

// renderPoseTelemetry - 渲染末端位姿与力反馈状态卡片
function renderPoseTelemetry() {
  const isSeven = elements.robotType.value === "7";
  const keys = isSeven ? ["x", "y", "z", "roll", "pitch", "yaw"] : ["x", "y", "z", "roll"];
  elements.endEffectorPoseReadout.replaceChildren();
  for (const key of keys) {
    const item = document.createElement("div");
    item.className = "pose-item";
    const label = document.createElement("span");
    label.textContent = key;
    const val = document.createElement("strong");
    const raw = endEffectorPose?.[key];
    val.textContent = hasEndEffectorPose && Number.isFinite(Number(raw))
      ? Number(raw).toFixed(3)
      : "--";
    item.append(label, val);
    elements.endEffectorPoseReadout.append(item);
  }

  elements.badgePose.textContent = hasEndEffectorPose ? "位姿就绪" : "位姿缺失(禁用末端绝对)";
  elements.badgePose.className = `fb-badge ${hasEndEffectorPose ? "ok" : "warn"}`;

  const hasForce = hasWrench || hasGripperForce;
  elements.badgeWrench.textContent = hasForce
    ? (hasWrench ? "力反馈就绪" : "仅夹持力就绪")
    : "力反馈缺失";
  elements.badgeWrench.className = `fb-badge ${hasForce ? "ok" : "warn"}`;
}

// renderTelemetry - 渲染关节遥测数据（名称、进度条、数值）
function renderTelemetry() {
  elements.jointTelemetry.replaceChildren(); // 清空现有内容
  if (!robot || !scene) {
    return;
  }

  const count = expectedFeedbackJointCount();
  for (let index = 0; index < count; index += 1) {
    const joint = robot.movableJoints[index];
    const value = Number(jointValues[index] ?? 0); // 当前反馈关节角度值，单位：度
    const current = Number(jointCurrents[index]);  // 当前反馈关节电流
    const row = document.createElement("div");
    row.className = "joint-row";

    // 关节名称
    const name = document.createElement("span");
    name.textContent = joint?.name || `Joint${index + 1}`;

    // 关节进度条（显示当前角度在限位范围内的位置）
    const meter = document.createElement("div");
    meter.className = "joint-meter";
    const fill = document.createElement("span");
    const lower = Number.isFinite(joint?.limit?.lower) ? radiansToDegrees(joint.limit.lower) : -180;
    const upper = Number.isFinite(joint?.limit?.upper) ? radiansToDegrees(joint.limit.upper) : 180;
    const ratio = upper > lower ? (value - lower) / (upper - lower) : 0.5;
    fill.style.width = `${Math.round(clamp(ratio, 0, 1) * 100)}%`;
    meter.append(fill);

    // 关节角度数值
    const number = document.createElement("span");
    number.className = "joint-position";
    number.textContent = `${formatNumber(value)}°`;

    const currentText = document.createElement("span");
    currentText.className = "joint-current";
    currentText.textContent = Number.isFinite(current) ? `${formatNumber(current)} mA` : "-- mA";

    row.append(name, meter, number, currentText);
    elements.jointTelemetry.append(row);
  }
}

// renderKeymap - 渲染按键映射UI，显示当前模式的按键提示和高亮
function renderKeymap(activeKeys = inputController?.getActiveKeys?.() || new Set()) {
  elements.keymapGrid.replaceChildren(); // 清空现有内容

  // 主端设备（Sigma.7 / Omni）：显示对应的空格/力阱操作提示
  if (HAPTIC_SOURCES.has(inputSource)) {
    elements.keymapGrid.className = "keymap-grid mode-haptic";
    const cell = document.createElement("div");
    cell.className = "keymap-cell";
    const title = document.createElement("strong");
    if (controlMode === "carte_vel" && inputSource === "sigma7") {
      title.textContent = "Sigma.7 虚拟力阱速度映射（松手回零）";
    } else if (controlMode === "carte_vel") {
      title.textContent = "Omni 空间位置速度映射";
    } else {
      title.textContent = "末端空间位置增量映射";
    }
    const segments = document.createElement("div");
    segments.className = "keymap-segments";
    const segment = document.createElement("span");
    if (controlMode === "carte_vel" && inputSource === "sigma7") {
      segment.className = `keymap-segment${sigma7Connected ? " active" : ""}`;
      const direction = document.createElement("b");
      direction.textContent = sigma7Connected ? "力阱就绪" : "等待连接";
      const keyText = document.createElement("em");
      keyText.textContent = "无需空格";
      segment.append(direction, keyText);
    } else {
      segment.className = `keymap-segment${hapticState.engaged ? " active" : ""}`;
      const direction = document.createElement("b");
      direction.textContent = hapticState.engaged ? "按住" : "激活";
      const keyText = document.createElement("em");
      keyText.textContent = "空格";
      segment.append(direction, keyText);
    }
    segments.append(segment);
    cell.append(title, segments);
    elements.keymapGrid.append(cell);
    return;
  }

  elements.keymapGrid.className = `keymap-grid mode-${controlMode}`;
  // 根据当前模式生成按键映射表
  for (const item of keymapFor(elements.robotType.value, controlMode, activeKeys)) {
    const cell = document.createElement("div");
    cell.className = "keymap-cell";
    const title = document.createElement("strong");
    title.textContent = item.label;
    const segments = document.createElement("div");
    segments.className = "keymap-segments";
    for (const key of item.keys) {
      const segment = document.createElement("span");
      // 按键按下时添加active类以高亮显示
      segment.className = `keymap-segment${key.active ? " active" : ""}`;
      const direction = document.createElement("b");
      direction.textContent = key.label;
      const keyText = document.createElement("em");
      keyText.textContent = key.text;
      segment.append(direction, keyText);
      segments.append(segment);
    }
    cell.append(title, segments);
    elements.keymapGrid.append(cell);
  }
}

// applyConfigToInputs - 将当前配置值填入UI输入框
function applyConfigToInputs() {
  // 网络配置：状态通道与控制通道共用同一个 WebSocket 网关，靠路径区分角色
  elements.gatewayIp.value = config.network?.udp?.wsHost ?? config.network?.state?.ip ?? "127.0.0.1";
  elements.gatewayPort.value = config.network?.udp?.wsPort ?? config.network?.state?.port ?? 9000;
  // 发送频率与速度默认值
  elements.sendRate.value = config.control?.sendRate ?? 30;
  elements.linearSpeed.value = config.control?.linearSpeed ?? config.control?.cartesianStep ?? 0.02;
  elements.angularSpeed.value = config.control?.angularSpeed ?? config.control?.rotationStep ?? 0.2;
  elements.jointSpeed.value = config.control?.jointSpeed ?? config.control?.jointStep ?? 0.2;
  // 视频配置
  elements.videoUrl.value = config.video?.url ?? config.video?.defaultUrl ?? "rtsp://192.168.1.168:8554/0";
  elements.videoTransport.value = config.video?.transport ?? "auto";
  // 机械臂类型和基座朝向
  if (config.robotType) {
    elements.robotType.value = config.robotType;
  }
  if (config.baseOrientation) {
    elements.baseOrientation.value = config.baseOrientation;
  }
  // 轨迹到位容差
  elements.trajectoryTolerance.value = config.trajectory?.tolerance ?? 0.5;
}

// updateChannelStatus - 更新通道连接状态的UI显示
function updateChannelStatus() {
  // 状态通道状态
  const stateStatus = stateChannel.connected ? "已连接" : channelStatusText(stateChannel.state);
  // 控制通道状态
  const commandStatus = commandChannel.connected ? "已连接" : channelStatusText(commandChannel.state);
  elements.controlStatus.textContent = `状态: ${stateStatus} | 控制: ${commandStatus}`;
  // 更新连接按钮的文字和样式
  elements.connectState.textContent = stateChannel.active ? "断开状态" : "连接状态";
  elements.connectState.classList.toggle("active", stateChannel.connected);
  elements.connectCommand.textContent = commandChannel.active ? "断开控制" : "连接控制";
  elements.connectCommand.classList.toggle("active", commandChannel.connected);
  updateRuntimeStatus();
}

// channelStatusText - 将通道状态码转换为中文描述
function channelStatusText(state) {
  const map = {
    idle: "未连接",
    connecting: "连接中",
    reconnecting: "重连中",
    open: "已连接",
    closed: "已断开",
    error: "连接错误"
  };
  return map[state] || state;
}

// toggleChannel - 切换WebSocket通道的连接/断开状态
function toggleChannel(channel, label) {
  if (channel.active) {
    // 当前活跃则断开
    channel.disconnect();
  } else {
    // 当前未连接则建立连接：同一个网关端口，按路径区分状态/控制通道
    const ip = elements.gatewayIp.value;
    const port = Number(elements.gatewayPort.value);
    const path = label === "state" ? "/state" : "/command";
    const url = buildWebSocketUrl(ip, port, path);
    channel.connect(url);
  }
}

// handleStateMessage - 处理状态通道收到的消息（关节反馈帧）
async function handleStateMessage(data) {
  const payload = parseJsonMessage(data);
  if (payload?.type === "sigma7_status") {
    updateSigma7Status(Boolean(payload.connected));
    return;
  }
  if (payload?.type === "omni_status") {
    omniConnected = Boolean(payload.connected);
    updateInputStatus();
    return;
  }
  if (payload?.type === "haptic_state") {
    updateHapticState(payload);
    return;
  }
  if (payload?.type === "sigma7_command") {
    updateLastCommand(payload.frame);
    return;
  }
  if (payload?.type === "gateway" && typeof payload.sigma7Connected === "boolean") {
    lastHapticStateSeq = 0;
    lastEngageStateSeq = 0;
    updateSigma7Status(payload.sigma7Connected);
    if (typeof payload.omniConnected === "boolean") {
      omniConnected = payload.omniConnected;
      updateInputStatus();
    }
    return;
  }
  if (!robot) {
    return; // 未加载模型时忽略
  }
  // 解析状态帧数据
  const parsed = await parseStateFrame(data, robot);
  if (parsed) {
    handleStateFrame(parsed);
  }
}

// handleCommandMessage - 处理控制通道收到的消息（网关响应）
function handleCommandMessage(data) {
  const payload = parseJsonMessage(data);
  // 增量映射开关回执：网关可能拒绝（无新鲜位置帧 / 非增量或速度模式 / 急停锁定），以网关为准
  if (payload?.type === "haptic_engage" && typeof payload.engaged === "boolean") {
    const ackSeq = Number(payload.stateSeq) || 0;
    if (ackSeq > 0) {
      lastEngageStateSeq = ackSeq;
    }
    if (!payload.engaged || ackSeq === 0 || lastHapticStateSeq >= ackSeq) {
      pendingEngage = null;
    }
    const changed = payload.engaged !== hapticState.engaged;
    hapticState.engaged = payload.engaged;
    if (payload.engaged) {
      const ackZero = normalizeZeroPoint(payload.zero, hapticState.zero);
      if (ackZero) {
        hapticState.zero = ackZero;
        hapticState.relative = computeRelativePose(hapticState.absolute, ackZero);
      }
    } else {
      hapticState.zero = null;
      hapticState.relative = createEmptyRelative();
    }
    if (changed || payload.reason || payload.engaged) {
      updateHapticReadout();
      renderKeymap();
      updateInputStatus();
      if (!payload.engaged && payload.reason) {
        const label = INPUT_SOURCE_LABELS[inputSource] || inputSource;
        elements.inputStatus.textContent = `${label} 未激活: ${payload.reason}`;
      }
    }
    return;
  }
  if (payload?.ok === false) {
    const message = `控制发送失败: ${payload.error || "UDP网关错误"}`;
    elements.controlStatus.textContent = message;
    if (controlMode === "joint_abs") {
      if (trajectoryState.running) {
        stopTrajectoryExecution(message);
      } else {
        elements.trajectoryStatus.textContent = message;
      }
      elements.absTargetStatus.textContent = message;
    } else if (controlMode === "carte_abs") {
      elements.absTargetStatus.textContent = message;
    }
  }
}

function parseJsonMessage(data) {
  try {
    return JSON.parse(String(data ?? ""));
  } catch {
    return null;
  }
}

function updateSigma7Status(connected) {
  sigma7Connected = connected;
  updateInputStatus();
}

function canSpaceEngage() {
  return controlMode === "carte_inc" || (controlMode === "carte_vel" && inputSource === "omni");
}

// setInputSource - 切换输入设备（键盘 / 手柄 / Sigma.7 / Omni 四选一）
function setInputSource(source) {
  const allowed = MODE_ALLOWED_SOURCES[controlMode] || ["keyboard"];
  if (!INPUT_SOURCE_LABELS[source] || !allowed.includes(source) || source === inputSource) {
    return;
  }
  // 切换前先松手，避免带着旧零点换设备
  if (hapticState.engaged) {
    engageHaptic(false, { force: true });
  }
  pendingEngage = null;
  hapticState.engaged = false;
  hapticState.zero = null;
  inputSource = source;
  // 切到 Sigma.7 / Omni 时立即载入该设备已缓存的最新坐标，避免显示旧设备数据或全0
  if (HAPTIC_SOURCES.has(source)) {
    const cached = hapticDevices[source] || createEmptyDeviceSnapshot();
    hapticState.connected = cached.connected;
    hapticState.absolute = { ...cached.absolute };
    hapticState.relative = { ...cached.relative };
    hapticState.roll = cached.absolute.roll;
    hapticState.gripper = cached.absolute.gripper;
  }
  // 严格互斥：同一时刻只启用选中的设备
  inputController.setEnabled({
    keyboard: source === "keyboard",
    gamepad: source === "gamepad"
  });
  updateSourceTabs();
  updateHapticReadout();
  sendInputSourceFrame();
  updateInputStatus();
  renderKeymap();
}

// updateSourceTabs - 同步四个胶囊按钮的选中态与读数区显隐
function updateSourceTabs() {
  const haptic = HAPTIC_SOURCES.has(inputSource);
  document.querySelectorAll(".input-source-tab").forEach((button) => {
    const active = button.dataset.source === inputSource;
    button.classList.toggle("active", active);
    button.setAttribute("aria-selected", String(active));
  });
  elements.hapticReadout.hidden = !haptic;
  // 输入区状态行重置，避免残留上一个设备的文案
  elements.inputDeviceStatus.classList.remove("connected");
}

// engageHaptic - 激活开关：true = 记录零点开始下发，false = 停车
function engageHaptic(engaged, options = {}) {
  if (!HAPTIC_SOURCES.has(inputSource)) {
    return;
  }
  if (engaged && (emergencyLocked || !canSpaceEngage())) {
    return;
  }
  if (engaged && hapticState.engaged && !options.force) {
    return;
  }
  // 未激活时的普通松开（含重复 keyup）直接忽略；主动释放用 force
  if (!engaged && !hapticState.engaged && !options.force) {
    return;
  }
  hapticState.engaged = engaged;
  if (engaged) {
    hapticState.zero = {
      x: hapticState.absolute.x,
      y: hapticState.absolute.y,
      z: hapticState.absolute.z,
      alpha: hapticState.absolute.alpha,
      beta: hapticState.absolute.beta,
      gamma: hapticState.absolute.gamma,
      roll: hapticState.absolute.roll
    };
    hapticState.relative = createEmptyRelative();
  } else {
    hapticState.zero = null;
    hapticState.relative = createEmptyRelative();
  }
  pendingEngage = commandChannel.connected ? { engaged, at: performance.now() } : null;
  // 先本地回显，网关连接时回执与 haptic_state 会再校正一次
  updateHapticReadout();
  renderKeymap();
  updateInputStatus();
  if (commandChannel.connected) {
    commandChannel.sendFrame({
      type: "haptic_engage",
      engaged,
      source: inputSource,
      mode: controlMode,
      robotType: elements.robotType.value
    });
  }
}

function normalizeZeroPoint(raw, fallback = null) {
  if (!raw || typeof raw !== "object") {
    return null;
  }
  const x = Number(raw.x);
  const y = Number(raw.y);
  const z = Number(raw.z);
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
    return null;
  }
  const rawAlpha = Number(raw.alpha ?? raw.roll);
  const rawBeta = Number(raw.beta);
  const rawGamma = Number(raw.gamma);
  const rawRoll = Number(raw.roll ?? raw.alpha);
  const fb = fallback && typeof fallback === "object" ? fallback : {};
  const alpha = Number.isFinite(rawAlpha) ? rawAlpha : (Number(fb.alpha) || 0);
  const beta = Number.isFinite(rawBeta) ? rawBeta : (Number(fb.beta) || 0);
  const gamma = Number.isFinite(rawGamma) ? rawGamma : (Number(fb.gamma) || 0);
  const roll = Number.isFinite(rawRoll) ? rawRoll : (Number.isFinite(Number(fb.roll)) ? Number(fb.roll) : alpha);
  return { x, y, z, alpha, beta, gamma, roll };
}

function normalizeDeviceSnapshot(raw, fallbackGripper = 0) {
  const abs = raw?.absolute || {};
  const rel = raw?.relative || {};
  return {
    connected: Boolean(raw?.connected),
    absolute: {
      x: Number(abs.x) || 0,
      y: Number(abs.y) || 0,
      z: Number(abs.z) || 0,
      alpha: Number(abs.alpha ?? abs.roll) || 0,
      beta: Number(abs.beta) || 0,
      gamma: Number(abs.gamma) || 0,
      roll: Number(abs.roll ?? abs.alpha) || 0,
      gripper: Number(abs.gripper ?? fallbackGripper) || 0
    },
    relative: {
      x: Number(rel.x) || 0,
      y: Number(rel.y) || 0,
      z: Number(rel.z) || 0,
      alpha: Number(rel.alpha ?? rel.roll) || 0,
      beta: Number(rel.beta) || 0,
      gamma: Number(rel.gamma) || 0,
      roll: Number(rel.roll ?? rel.alpha) || 0
    }
  };
}

// updateHapticState - 处理网关推送的主端设备状态与绝对/相对位置
function updateHapticState(payload) {
  if (payload.devices && typeof payload.devices === "object") {
    for (const dev of ["sigma7", "omni"]) {
      if (payload.devices[dev]) {
        hapticDevices[dev] = normalizeDeviceSnapshot(payload.devices[dev]);
      }
    }
    if (payload.devices.sigma7) {
      sigma7Connected = hapticDevices.sigma7.connected;
    }
    if (payload.devices.omni) {
      omniConnected = hapticDevices.omni.connected;
    }
  } else if (HAPTIC_SOURCES.has(payload.source)) {
    hapticDevices[payload.source] = normalizeDeviceSnapshot(payload, payload.gripper);
    if (payload.source === "sigma7") {
      sigma7Connected = hapticDevices.sigma7.connected;
    }
    if (payload.source === "omni") {
      omniConnected = hapticDevices.omni.connected;
    }
  }

  if (!HAPTIC_SOURCES.has(inputSource)) {
    return;
  }

  const incomingSeq = Number(payload.stateSeq) || 0;
  if (incomingSeq > 0) {
    lastHapticStateSeq = incomingSeq;
  }

  const syncEngageFromGateway = commandChannel.connected && payload.source === inputSource;
  let ignoreStaleEngage = false;
  let engagedChanged = false;
  if (syncEngageFromGateway) {
    const incomingEngaged = Boolean(payload.engaged);
    const isStaleBySeq = incomingSeq > 0 && lastEngageStateSeq > 0 && incomingSeq < lastEngageStateSeq;
    ignoreStaleEngage = Boolean(
      isStaleBySeq
      || (pendingEngage && (performance.now() - pendingEngage.at < 200) && incomingEngaged !== pendingEngage.engaged)
    );
    if (!ignoreStaleEngage) {
      engagedChanged = hapticState.engaged !== incomingEngaged;
      hapticState.engaged = incomingEngaged;
      if (incomingEngaged) {
        const incomingZero = normalizeZeroPoint(payload.zero, hapticState.zero);
        if (incomingZero) {
          hapticState.zero = incomingZero;
        }
      } else {
        hapticState.zero = null;
      }
      if (pendingEngage && incomingEngaged === pendingEngage.engaged) {
        pendingEngage = null;
      }
    }
    hapticState.mode = payload.mode || controlMode;
  }

  const snapshot = payload.source === inputSource
    ? normalizeDeviceSnapshot(payload, payload.gripper)
    : hapticDevices[inputSource];

  if (snapshot) {
    hapticState.connected = snapshot.connected;
    hapticState.absolute = { ...snapshot.absolute };
    if (syncEngageFromGateway && !ignoreStaleEngage) {
      if (Boolean(payload.engaged)) {
        const hasRelative = Boolean(
          payload.relative && typeof payload.relative === "object"
        );
        const hasRelRot = Boolean(
          hasRelative && ("alpha" in payload.relative || "roll" in payload.relative)
        );
        if (hasRelative && hasRelRot) {
          hapticState.relative = { ...snapshot.relative };
        } else if (hapticState.zero) {
          const computed = computeRelativePose(snapshot.absolute, hapticState.zero);
          hapticState.relative = hasRelative
            ? { ...computed, x: snapshot.relative.x, y: snapshot.relative.y, z: snapshot.relative.z }
            : computed;
        } else if (hasRelative) {
          hapticState.relative = { ...snapshot.relative };
        }
      } else {
        hapticState.relative = createEmptyRelative();
      }
    } else if (hapticState.engaged && hapticState.zero) {
      hapticState.relative = computeRelativePose(snapshot.absolute, hapticState.zero);
    } else {
      hapticState.relative = createEmptyRelative();
    }
    hapticState.roll = snapshot.absolute.roll;
    hapticState.gripper = snapshot.absolute.gripper;
  }

  hapticState.forceTarget = payload.forceTarget || "";
  elements.inputDeviceStatus.title = hapticState.forceTarget
    ? `力帧 → ${hapticState.forceTarget}`
    : "";
  updateHapticReadout();
  updateInputStatus();
  if (engagedChanged) {
    renderKeymap();
  }
}

// updateHapticReadout - 动态渲染主端读数（Sigma.7 展示 7 个量，Omni 展示 5 个量）
function updateHapticReadout() {
  if (!HAPTIC_SOURCES.has(inputSource)) {
    elements.hapticReadout.hidden = true;
    return;
  }
  elements.hapticReadout.hidden = false;
  const showRelative = canSpaceEngage() && hapticState.engaged;
  const pose = showRelative ? hapticState.relative : hapticState.absolute;
  const abs = hapticState.absolute;

  const items = inputSource === "sigma7"
    ? [
        { label: showRelative ? "ΔX" : "X", value: pose.x.toFixed(3), unit: "m" },
        { label: showRelative ? "ΔY" : "Y", value: pose.y.toFixed(3), unit: "m" },
        { label: showRelative ? "ΔZ" : "Z", value: pose.z.toFixed(3), unit: "m" },
        { label: showRelative ? "ΔAlpha" : "Alpha", value: pose.alpha.toFixed(1), unit: "°" },
        { label: showRelative ? "ΔBeta" : "Beta", value: pose.beta.toFixed(1), unit: "°" },
        { label: showRelative ? "ΔGamma" : "Gamma", value: pose.gamma.toFixed(1), unit: "°" },
        { label: "Gripper", value: abs.gripper.toFixed(1), unit: "°" }
      ]
    : [
        { label: showRelative ? "ΔX" : "X", value: pose.x.toFixed(3), unit: "m" },
        { label: showRelative ? "ΔY" : "Y", value: pose.y.toFixed(3), unit: "m" },
        { label: showRelative ? "ΔZ" : "Z", value: pose.z.toFixed(3), unit: "m" },
        { label: showRelative ? "ΔRoll" : "Roll", value: pose.roll.toFixed(1), unit: "°" },
        { label: "Gripper", value: abs.gripper.toFixed(1), unit: "°" }
      ];

  elements.hapticReadout.replaceChildren();
  for (const item of items) {
    const card = document.createElement("div");
    card.className = "haptic-axis";
    const span = document.createElement("span");
    span.textContent = item.label;
    const strong = document.createElement("strong");
    strong.textContent = item.value;
    const em = document.createElement("em");
    em.textContent = item.unit;
    card.append(span, strong, em);
    elements.hapticReadout.append(card);
  }

  const phaseCard = document.createElement("div");
  const isSigmaVel = controlMode === "carte_vel" && inputSource === "sigma7";
  const phaseActive = isSigmaVel ? sigma7Connected : hapticState.engaged;
  phaseCard.className = `haptic-axis haptic-phase${phaseActive ? " active" : ""}`;
  const phaseLabel = document.createElement("span");
  phaseLabel.textContent = controlMode === "carte_inc" ? "增量映射" : "速度映射";
  const phaseStrong = document.createElement("strong");
  if (isSigmaVel) {
    phaseStrong.textContent = sigma7Connected ? "力阱启用" : "未连接";
  } else if (canSpaceEngage()) {
    phaseStrong.textContent = hapticState.engaged ? "已激活·相对" : "未激活·绝对";
  } else {
    phaseStrong.textContent = hapticState.engaged ? "已激活" : "未激活";
  }
  const phaseEm = document.createElement("em");
  phaseEm.textContent = isSigmaVel ? "力阱" : "空格";
  phaseCard.append(phaseLabel, phaseStrong, phaseEm);
  elements.hapticReadout.append(phaseCard);
}

function sendInputSourceFrame() {
  if (commandChannel.connected) {
    commandChannel.sendFrame({
      type: "input_source",
      source: inputSource,
      robotType: elements.robotType.value,
      mode: controlMode,
      locked: emergencyLocked
    });
  }
}

function sendTuningFrame() {
  if (commandChannel.connected) {
    commandChannel.sendFrame({
      type: "tuning",
      linearSpeed: Number(elements.linearSpeed.value) || 0.02,
      angularSpeed: Number(elements.angularSpeed.value) || 0.2,
      jointSpeed: Number(elements.jointSpeed.value) || 0.2
    });
  }
}

// updateInputStatus - 输入区状态文案（含设备连接与映射激活状态）
function updateInputStatus() {
  if (HAPTIC_SOURCES.has(inputSource)) {
    const label = INPUT_SOURCE_LABELS[inputSource];
    const connected = inputSource === "sigma7" ? sigma7Connected : omniConnected;
    elements.inputDeviceStatus.hidden = false;
    elements.inputDeviceStatus.lastElementChild.textContent = connected
      ? `${label} 已连接`
      : `${label} 未连接`;
    elements.inputDeviceStatus.classList.toggle("connected", connected);
    if (!connected) {
      elements.inputStatus.textContent = `等待 ${label} 位置数据`;
    } else if (controlMode === "carte_vel" && inputSource === "sigma7") {
      elements.inputStatus.textContent = `${label} 已连接（虚拟力阱速度控制，松手归零）`;
    } else if (controlMode === "carte_inc") {
      elements.inputStatus.textContent = hapticState.engaged
        ? (commandChannel.connected
          ? `${label} 增量映射已激活（相对坐标），松开空格停止`
          : `${label} 增量映射已激活（相对坐标，控制通道未连接仅本地显示），松开空格停止`)
        : `${label} 已连接（显示绝对坐标），按住空格标零并激活增量映射`;
    } else if (controlMode === "carte_vel") {
      elements.inputStatus.textContent = hapticState.engaged
        ? (commandChannel.connected
          ? `${label} 速度映射已激活（相对坐标），松开空格停止`
          : `${label} 速度映射已激活（相对坐标，控制通道未连接仅本地显示），松开空格停止`)
        : `${label} 已连接（显示绝对坐标），按住空格标零并激活速度映射`;
    } else {
      elements.inputStatus.textContent = `${label} 已连接，当前模式不支持主端映射`;
    }
    return;
  }

  const gamepad = inputController?.getPrimaryGamepad?.() || null;
  if (inputSource === "gamepad") {
    elements.inputDeviceStatus.hidden = true;
    elements.inputStatus.textContent = gamepad
      ? "手柄输入已启用（键盘已屏蔽）"
      : "手柄输入已选择，请连接手柄";
    return;
  }

  elements.inputDeviceStatus.hidden = true;
  if (controlMode === "joint_abs" || controlMode === "carte_abs") {
    elements.inputStatus.textContent = `${MODE_LABELS[controlMode]}：请在下方输入目标位置并点击“发送目标”`;
  } else {
    elements.inputStatus.textContent = gamepad
      ? `键盘输入已启用（手柄已连接: ${gamepad.id}）`
      : "键盘输入已启用（未检测到手柄）";
  }
}

function updateInputSourceAvailability() {
  const allowed = MODE_ALLOWED_SOURCES[controlMode] || ["keyboard"];
  document.querySelectorAll(".input-source-tab").forEach((button) => {
    button.disabled = !allowed.includes(button.dataset.source);
  });
  if (!allowed.includes(inputSource)) {
    const preferred = allowed.includes("omni") && omniConnected && !sigma7Connected
      ? "omni"
      : allowed[0];
    setInputSource(preferred);
  }
}

function updateLastCommand(frame, force = false) {
  const now = Date.now();
  if (force || now - lastCommandViewAt > 100) {
    lastCommandViewAt = now;
    elements.lastCommand.textContent = JSON.stringify(frame, null, 2);
  }
}

// setMode - 设置控制模式（6 种协议模式）
function setMode(mode, options = {}) {
  if (!MODE_LABELS[mode]) {
    return;
  }
  if (mode === "elbow_vel" && elements.robotType.value !== "7") {
    mode = "carte_vel";
  }
  if (mode === "carte_abs" && !hasEndEffectorPose) {
    if (!options.silent) {
      elements.absTargetStatus.textContent = "缺少末端位姿反馈，末端绝对位置控制模式已禁用";
    }
    return;
  }
  if (mode === controlMode && !options.force && !options.silent) {
    return;
  }
  if (trajectoryState.running && mode !== "joint_abs") {
    stopTrajectoryExecution("已切换控制模式，轨迹执行已停止");
  }
  if (hapticState.engaged && mode !== controlMode) {
    engageHaptic(false, { force: true });
  }
  controlMode = mode;
  document.querySelectorAll(".mode-switch button").forEach((button) => {
    button.classList.toggle("active", button.dataset.mode === mode);
  });

  // 面板分流显隐
  const isVelocity = VELOCITY_MODES.has(mode);
  const isAbs = mode === "joint_abs" || mode === "carte_abs";
  elements.speedControlBar.hidden = !isVelocity;
  elements.linearSpeedField.hidden = !(mode === "carte_vel" || mode === "elbow_vel");
  elements.angularSpeedField.hidden = mode !== "carte_vel";
  elements.jointSpeedField.hidden = mode !== "joint_vel";
  elements.absTargetPanel.hidden = !isAbs;
  elements.trajectoryPanel.hidden = mode !== "joint_abs";

  inputController.setMode(mode);
  updateInputSourceAvailability();
  if (isAbs) {
    renderAbsTargetInputs();
  }
  if (!options.silent && commandChannel.connected) {
    const frame = inputController.modeFrame(mode);
    commandChannel.sendFrame(frame);
    sendInputSourceFrame();
  }
  updateHapticReadout();
  updateInputStatus();
  renderKeymap();
  updateRuntimeStatus();
}

// updateModeAvailability - 根据机械臂类型与末端位姿状态更新模式按钮可用性
function updateModeAvailability() {
  const isSeven = elements.robotType.value === "7";
  document.querySelectorAll(".mode-switch button").forEach((button) => {
    if (button.dataset.mode === "elbow_vel") {
      button.disabled = !isSeven;
      button.title = isSeven ? "" : "肘部速度仅 7 功能机械臂支持";
    } else if (button.dataset.mode === "carte_abs") {
      button.disabled = !hasEndEffectorPose;
      button.title = hasEndEffectorPose ? "" : "缺少末端位姿反馈时禁用";
    }
  });
  if ((controlMode === "elbow_vel" && !isSeven) || (controlMode === "carte_abs" && !hasEndEffectorPose)) {
    setMode("carte_vel");
  }
}

// ─── 绝对位置输入面板（joint_abs / carte_abs） ────────────────────────

function absFieldSpecs() {
  const isSeven = elements.robotType.value === "7";
  if (controlMode === "joint_abs") {
    const count = isSeven ? 7 : 5;
    return Array.from({ length: count }, (_, index) => {
      const jointName = robot?.movableJoints?.[index]?.name;
      return {
        key: `q${index + 1}`,
        label: jointName ? `q${index + 1} (${jointName})` : `q${index + 1}`,
        unit: "°",
        fallback: () => Number(jointValues[index])
      };
    });
  }
  const carteKeys = isSeven
    ? [
        { key: "x", label: "x", unit: "m" },
        { key: "y", label: "y", unit: "m" },
        { key: "z", label: "z", unit: "m" },
        { key: "roll", label: "roll", unit: "°" },
        { key: "pitch", label: "pitch", unit: "°" },
        { key: "yaw", label: "yaw", unit: "°" },
        { key: "gripper", label: "gripper", unit: "°" }
      ]
    : [
        { key: "x", label: "x", unit: "m" },
        { key: "y", label: "y", unit: "m" },
        { key: "z", label: "z", unit: "m" },
        { key: "roll", label: "roll", unit: "°" },
        { key: "gripper", label: "gripper", unit: "°" }
      ];
  return carteKeys.map((item) => ({
    ...item,
    fallback: () => {
      if (item.key === "gripper") {
        return Number(jointValues[expectedFeedbackJointCount() - 1]);
      }
      return hasEndEffectorPose ? Number(endEffectorPose?.[item.key]) : NaN;
    }
  }));
}

function renderAbsTargetInputs() {
  if (controlMode !== "joint_abs" && controlMode !== "carte_abs") {
    return;
  }
  const specs = absFieldSpecs();
  elements.absTargetTitle.textContent = controlMode === "joint_abs"
    ? `关节空间期望绝对角度（${elements.robotType.value}自由度）`
    : `末端空间期望绝对位姿（${elements.robotType.value}自由度）`;
  elements.absTargetInputs.replaceChildren();
  for (const spec of specs) {
    const label = document.createElement("label");
    label.textContent = `${spec.label} (${spec.unit})`;
    const input = document.createElement("input");
    input.type = "number";
    input.step = "any";
    input.dataset.absKey = spec.key;
    const fb = spec.fallback();
    input.placeholder = Number.isFinite(fb) ? fb.toFixed(3) : "当前值";
    label.append(input);
    elements.absTargetInputs.append(label);
  }
  elements.absTargetStatus.textContent = "";
}

function updateAbsPlaceholders() {
  if (controlMode !== "joint_abs" && controlMode !== "carte_abs") {
    return;
  }
  const specs = absFieldSpecs();
  const inputs = [...elements.absTargetInputs.querySelectorAll("input[data-abs-key]")];
  specs.forEach((spec, index) => {
    const input = inputs[index];
    if (input) {
      const fb = spec.fallback();
      input.placeholder = Number.isFinite(fb) ? fb.toFixed(3) : "当前值";
    }
  });
}

function fillAbsTargetsFromFeedback() {
  const specs = absFieldSpecs();
  const inputs = [...elements.absTargetInputs.querySelectorAll("input[data-abs-key]")];
  let filled = 0;
  specs.forEach((spec, index) => {
    const input = inputs[index];
    const fb = spec.fallback();
    if (input && Number.isFinite(fb)) {
      input.value = fb.toFixed(4).replace(/\.?0+$/, "");
      filled += 1;
    }
  });
  elements.absTargetStatus.textContent = filled
    ? `已填入 ${filled} 个当前反馈值`
    : "当前无可用反馈值";
}

function clearAbsTargets() {
  elements.absTargetInputs.querySelectorAll("input[data-abs-key]").forEach((input) => {
    input.value = "";
  });
  elements.absTargetStatus.textContent = "已清空输入";
}

function sendAbsoluteTarget() {
  if (emergencyLocked) {
    elements.absTargetStatus.textContent = "急停锁定中，无法下发目标";
    return;
  }
  if (!commandChannel.connected) {
    elements.absTargetStatus.textContent = "请先连接控制通道";
    return;
  }
  const specs = absFieldSpecs();
  const inputs = [...elements.absTargetInputs.querySelectorAll("input[data-abs-key]")];
  const anyFilled = inputs.some((input) => input.value.trim() !== "");
  if (!anyFilled) {
    elements.absTargetStatus.textContent = "输入全空，未发送指令";
    return;
  }

  const values = [];
  const targetObj = {};
  for (let index = 0; index < specs.length; index += 1) {
    const spec = specs[index];
    const raw = (inputs[index]?.value ?? "").trim();
    let num;
    if (raw === "") {
      num = spec.fallback();
      if (!Number.isFinite(num)) {
        elements.absTargetStatus.textContent = `${spec.label} 为空且缺少当前机械臂反馈，未发送`;
        return;
      }
    } else {
      num = Number(raw);
      if (!Number.isFinite(num)) {
        elements.absTargetStatus.textContent = `${spec.label} 输入数值无效`;
        return;
      }
    }
    values.push(num);
    targetObj[spec.key] = num;
  }

  const frame = controlMode === "joint_abs"
    ? {
        type: "control",
        mode: "joint_abs",
        robotType: elements.robotType.value,
        timestamp: Date.now(),
        target: values
      }
    : {
        type: "control",
        mode: "carte_abs",
        robotType: elements.robotType.value,
        timestamp: Date.now(),
        target: targetObj
      };
  commandChannel.sendFrame(frame);
  updateLastCommand(frame, true);
  elements.absTargetStatus.textContent = "绝对目标指令已下发";
}

// setCameraProjection - 设置3D视图的相机投影模式
function setCameraProjection(mode) {
  renderer.setProjection(mode);
  // 更新投影按钮的active状态
  document.querySelectorAll("[data-camera]").forEach((button) => {
    button.classList.toggle("active", button.dataset.camera === mode);
  });
}

// toggleSimulation - 切换模拟状态
// 模拟状态下，即使未连接状态通道，也会用内部关节值驱动3D模型
function toggleSimulation() {
  if (simulationTimer) {
    // 关闭模拟
    clearInterval(simulationTimer);
    simulationTimer = null;
    elements.toggleSimulation.textContent = "模拟状态";
    elements.toggleSimulation.setAttribute("aria-pressed", "false");
  } else {
    // 开启模拟：定时用当前关节值更新场景
    simulationTimer = setInterval(() => {
      if (robot && scene) {
        updateScene();
      }
    }, 50); // 20Hz模拟刷新率
    elements.toggleSimulation.textContent = "停止模拟";
    elements.toggleSimulation.setAttribute("aria-pressed", "true");
  }
}

// restartCommandLoop - 重启控制指令发送循环
// 根据发送频率设置定时器，周期性发送控制指令
function restartCommandLoop() {
  // 清除旧的定时器
  if (commandTimer) {
    clearInterval(commandTimer);
    commandTimer = null;
  }
  // 获取发送频率（Hz），转换为间隔毫秒数
  const rate = Math.max(1, Number(elements.sendRate.value) || 30);
  const interval = Math.round(1000 / rate);
  // 启动新的定时器
  commandTimer = setInterval(sendCommandFrame, interval);
}

// sendCommandFrame - 计算并发送一帧速度控制指令（仅在速度模式下由浏览器发送）
function sendCommandFrame() {
  // 仅速度模式（joint_vel / carte_vel / elbow_vel）定时发送键盘/手柄指令
  if (!VELOCITY_MODES.has(controlMode)) {
    return;
  }
  // 急停锁定时不发送常规指令
  if (emergencyLocked) {
    return;
  }
  // 控制通道未连接时不发送
  if (!commandChannel.connected) {
    return;
  }
  // Sigma.7 / Omni 的控制帧由网关直接生成，浏览器不再发送键盘/手柄帧
  if (HAPTIC_SOURCES.has(inputSource)) {
    return;
  }
  // 读取当前速度参数
  const tuning = {
    linearSpeed: Number(elements.linearSpeed.value) || 0.02,
    angularSpeed: Number(elements.angularSpeed.value) || 0.2,
    jointSpeed: Number(elements.jointSpeed.value) || 0.2
  };
  // 根据输入状态计算控制指令
  const frame = inputController.computeCommand(tuning);
  // 发送指令帧
  commandChannel.sendFrame(frame);
  // 更新指令帧UI显示（节流：最多每100ms更新一次）
  updateLastCommand(frame);
}

// handleStateFrame - 处理已解析的状态帧，支持根据 arm 自动切换机械臂
async function handleStateFrame(parsed) {
  if (!parsed?.joints?.length) {
    return;
  }
  if (parsed.arm && (parsed.arm === "5" || parsed.arm === "7") && parsed.arm !== elements.robotType.value) {
    if (switchingRobotTo !== parsed.arm) {
      switchingRobotTo = parsed.arm;
      elements.robotType.value = parsed.arm;
      try {
        await handleRobotTypeChange({ fromFeedback: true });
      } finally {
        switchingRobotTo = null;
      }
    }
  }
  applyParsedFeedback(parsed);
}

function applyParsedFeedback(parsed) {
  jointValues = normalizeFeedbackArray(parsed.joints, jointValues, 0);
  jointCurrents = normalizeFeedbackArray(parsed.currents, jointCurrents, NaN);
  hasEndEffectorPose = Boolean(parsed.hasEndEffectorPose && parsed.endEffectorPose);
  endEffectorPose = hasEndEffectorPose ? parsed.endEffectorPose : null;
  hasWrench = Boolean(parsed.hasWrench && parsed.wrench);
  robotWrench = hasWrench ? parsed.wrench : null;
  hasGripperForce = Boolean(parsed.hasGripperForce);
  gripperForce = Number.isFinite(Number(parsed.gripperForce)) ? Number(parsed.gripperForce) : 0;
  gripperStatus = Number.isFinite(Number(parsed.gripperStatus)) ? Number(parsed.gripperStatus) : 0;
  updateModeAvailability();
  lastStateAt = Date.now();
  captureTrajectorySample();
  scheduleStateRender();
  if (trajectoryState.running && trajectoryState.waiting && trajectoryState.data) {
    checkTrajectoryPointReached(jointValues);
  }
}

function normalizeFeedbackArray(values, previous = [], fallback = 0) {
  const count = expectedFeedbackJointCount();
  const next = previous.slice(0, count);
  while (next.length < count) {
    next.push(fallback);
  }
  if (!Array.isArray(values)) {
    return next;
  }
  for (let index = 0; index < Math.min(values.length, count); index += 1) {
    const value = Number(values[index]);
    next[index] = Number.isFinite(value) ? value : fallback;
  }
  return next;
}

function expectedFeedbackJointCount() {
  return String(elements.robotType.value) === "7" ? 7 : 5;
}

// scheduleStateRender - 调度状态渲染（使用requestAnimationFrame节流，避免过高刷新率）
function scheduleStateRender() {
  if (stateRenderRaf) {
    return; // 已有待执行的渲染帧，跳过
  }
  stateRenderRaf = requestAnimationFrame(() => {
    stateRenderRaf = 0;
    // 节流：距上次渲染不足30ms时跳过
    const now = performance.now();
    if (now - lastStateRenderAt < 30) {
      scheduleStateRender();
      return;
    }
    lastStateRenderAt = now;
    // 更新3D场景和遥测UI
    updateScene();
  });
}

function startTrajectoryRecording() {
  if (!robot) {
    elements.trajectoryRecordStatus.textContent = "请先加载URDF模型";
    return;
  }
  if (trajectoryState.running) {
    elements.trajectoryRecordStatus.textContent = "轨迹执行期间不能开始录制";
    return;
  }
  if (emergencyLocked) {
    elements.trajectoryRecordStatus.textContent = "请先解除急停";
    return;
  }
  const count = expectedTrajectoryJointCount(elements.robotType.value);
  if (robot.movableJoints.length < count) {
    elements.trajectoryRecordStatus.textContent = `关节数据不足，当前轨迹需要 ${count} 个关节`;
    return;
  }

  trajectoryRecordState.recording = true;
  trajectoryRecordState.samples = [];
  trajectoryRecordState.jointNames = robot.movableJoints.slice(0, count).map((joint) => joint.name);
  trajectoryRecordState.lastSampleAt = 0;
  if (lastStateAt && Date.now() - lastStateAt <= 3000 && jointValues.length >= count) {
    captureTrajectorySample(true);
  } else {
    elements.trajectoryRecordStatus.textContent = stateChannel.connected
      ? "等待第一帧有效关节反馈..."
      : "等待关节反馈，请连接状态通道";
  }
  updateTrajectoryRecordingUi();
}

function captureTrajectorySample(force = false) {
  if (!trajectoryRecordState.recording) {
    return;
  }
  const now = Date.now();
  const interval = Math.min(5000, Math.max(20, Number(elements.trajectoryRecordInterval.value) || 100));
  if (!force && now - trajectoryRecordState.lastSampleAt < interval) {
    return;
  }

  const count = trajectoryRecordState.jointNames.length;
  const values = jointValues.slice(0, count).map(Number);
  if (values.length !== count || values.some((value) => !Number.isFinite(value))) {
    return;
  }
  trajectoryRecordState.lastSampleAt = now;

  const previous = trajectoryRecordState.samples.at(-1);
  const unchanged = previous && values.every((value, index) => Math.abs(value - previous[index]) < 0.001);
  if (unchanged) {
    return;
  }
  trajectoryRecordState.samples.push(values);
  elements.trajectoryRecordStatus.textContent =
    `录制中：${trajectoryRecordState.samples.length} 个点（首点为起始姿态）`;
  updateTrajectoryRecordingUi();
}

function stopTrajectoryRecording(reason = "") {
  if (!trajectoryRecordState.recording) {
    return;
  }
  captureTrajectorySample(true);
  trajectoryRecordState.recording = false;
  updateTrajectoryRecordingUi();
  const count = trajectoryRecordState.samples.length;
  elements.trajectoryRecordStatus.textContent = reason || (count
    ? `录制已停止：${count} 个点（${Math.max(0, count - 1)} 个执行点）`
    : "录制已停止：未收到有效关节反馈");
}

async function saveTrajectoryRecording() {
  if (trajectoryRecordState.recording) {
    stopTrajectoryRecording();
  }
  if (trajectoryRecordState.samples.length < 2) {
    elements.trajectoryRecordStatus.textContent = "至少需要起始姿态和一个轨迹点才能保存";
    return;
  }

  elements.saveTrajectoryRecord.disabled = true;
  elements.trajectoryRecordStatus.textContent = "正在保存轨迹...";
  try {
    const fileName = elements.trajectoryRecordName.value;
    const text = serializeTrajectoryRecording(
      trajectoryRecordState.jointNames,
      trajectoryRecordState.samples,
      fileName
    );
    const savedName = await saveTrajectoryFile(fileName, text, elements.robotType.value);
    elements.trajectoryRecordName.value = savedName;
    await refreshTrajectoryFiles(savedName);
    await loadSelectedTrajectory();
    elements.trajectoryRecordStatus.textContent =
      `已保存 ${savedName}：${trajectoryRecordState.samples.length} 个点`;
  } catch (error) {
    elements.trajectoryRecordStatus.textContent = `保存失败: ${error.message}`;
  } finally {
    updateTrajectoryRecordingUi();
  }
}

function resetTrajectoryRecording(reason = "尚未录制") {
  trajectoryRecordState.recording = false;
  trajectoryRecordState.samples = [];
  trajectoryRecordState.jointNames = [];
  trajectoryRecordState.lastSampleAt = 0;
  updateTrajectoryRecordingUi();
  elements.trajectoryRecordStatus.textContent = reason;
}

function updateTrajectoryRecordingUi() {
  const recording = trajectoryRecordState.recording;
  elements.startTrajectoryRecord.disabled = recording;
  elements.stopTrajectoryRecord.disabled = !recording;
  elements.saveTrajectoryRecord.disabled = recording || trajectoryRecordState.samples.length < 2;
  elements.trajectoryRecordName.disabled = recording;
  elements.trajectoryRecordInterval.disabled = recording;
  elements.startTrajectoryRecord.textContent = recording
    ? (trajectoryRecordState.samples.length ? "录制中" : "等待反馈")
    : "开始录制";
  elements.startTrajectoryRecord.classList.toggle("active", recording);
}

// refreshTrajectoryFiles - 刷新当前机械臂目录（arm5 / arm7）下的可用轨迹文件列表
async function refreshTrajectoryFiles(selectedName = elements.trajectoryFile.value) {
  const arm = elements.robotType.value === "5" ? "5" : "7";
  if (elements.trajectoryFolderLabel) {
    elements.trajectoryFolderLabel.textContent = `trajectory/arm${arm}`;
  }
  try {
    trajectoryState.files = await listTrajectoryFiles(arm);
  } catch {
    trajectoryState.files = [];
  }
  elements.trajectoryFile.replaceChildren();
  if (!trajectoryState.files.length) {
    const emptyOption = document.createElement("option");
    emptyOption.value = "";
    emptyOption.textContent = `arm${arm} 目录下暂无轨迹文件`;
    elements.trajectoryFile.append(emptyOption);
    return;
  }
  for (const name of trajectoryState.files) {
    const option = document.createElement("option");
    option.value = name;
    option.textContent = name;
    elements.trajectoryFile.append(option);
  }
  if (selectedName && trajectoryState.files.includes(selectedName)) {
    elements.trajectoryFile.value = selectedName;
  }
}

// loadSelectedTrajectory - 加载用户选择的轨迹文件并触发单次 MoveIt 风格 3D 预览
async function loadSelectedTrajectory() {
  const fileName = elements.trajectoryFile.value;
  if (!robot) {
    elements.trajectoryStatus.textContent = "请先加载URDF模型";
    return;
  }
  if (!fileName) {
    trajectoryState.data = null;
    clearTrajectoryStartPose();
    renderer.clearTrajectoryPreview();
    elements.trajectoryStatus.textContent = "当前目录下没有可选轨迹文件";
    return;
  }
  try {
    elements.trajectoryStatus.textContent = `正在加载 ${fileName}`;
    trajectoryState.data = await loadTrajectoryFile(fileName, robot, elements.robotType.value);
    trajectoryState.currentIndex = 0;
    showTrajectoryStartPose(trajectoryState.data);
    previewSelectedTrajectory();
    elements.trajectoryStatus.textContent =
      `已加载: ${fileName}（${trajectoryState.data.pointCount}个轨迹点，已生成3D预览）`;
  } catch (error) {
    trajectoryState.data = null;
    clearTrajectoryStartPose();
    renderer.clearTrajectoryPreview();
    elements.trajectoryStatus.textContent = `加载失败: ${error.message}`;
  }
}

// previewSelectedTrajectory - 构建轨迹关键帧场景并在 URDF 面板单次播放 MoveIt 风格预览
function previewSelectedTrajectory() {
  const data = trajectoryState.data;
  if (!robot || !data?.startPoint) {
    return;
  }
  const type = elements.robotType.value;
  const robotConfig = config.robots?.[type] || {};
  const keyframes = [data.startPoint, ...(data.points || [])];
  const previewScenes = keyframes.map((point) => buildKinematicScene(robot, point.values, {
    jointSigns: robotConfig.jointSigns,
    jointOffsets: robotConfig.jointOffsets,
    jointUnits: "degree",
    baseOrientation: elements.baseOrientation.value
  }));
  renderer.setTrajectoryPreview(previewScenes);
}

// showTrajectoryStartPose - 显示轨迹起始姿态信息
function showTrajectoryStartPose(data) {
  if (!data?.startPoint) {
    return;
  }
  const lines = data.jointNames.map((name, index) => {
    const value = data.startPoint.values[index];
    return `${name}: ${value.toFixed(3)}`;
  });
  elements.trajectoryStartPose.textContent = `起始姿态:\n${lines.join("\n")}`;
  elements.trajectoryStartPose.hidden = false;
}

// clearTrajectoryStartPose - 清除轨迹起始姿态显示
function clearTrajectoryStartPose() {
  elements.trajectoryStartPose.textContent = "";
  elements.trajectoryStartPose.hidden = true;
}

function validateTrajectoryStartPose(data) {
  const startValues = data?.startPoint?.values;
  if (!Array.isArray(startValues) || !startValues.length) {
    return { ok: false, message: "轨迹文件缺少起始姿态" };
  }
  if (!lastStateAt) {
    return { ok: false, message: "尚未收到机械臂状态反馈，无法校验起始姿态" };
  }
  if (Date.now() - lastStateAt > 3000) {
    return { ok: false, message: "机械臂状态反馈已超过3秒未更新，无法校验起始姿态" };
  }
  if (jointValues.length < startValues.length) {
    return { ok: false, message: "尚未收到完整关节反馈" };
  }

  const tolerance = Number(elements.trajectoryTolerance.value) || 0.01;
  const mismatches = [];
  for (let index = 0; index < startValues.length; index += 1) {
    const current = Number(jointValues[index]);
    const target = Number(startValues[index]);
    if (!Number.isFinite(current) || !Number.isFinite(target) || Math.abs(current - target) > tolerance) {
      const name = data.jointNames?.[index] || `Joint${index + 1}`;
      mismatches.push(`${name}: 当前${formatNumber(current)} / 起始${formatNumber(target)}`);
    }
  }

  if (mismatches.length) {
    return {
      ok: false,
      message: `当前姿态与轨迹起始姿态不一致（容差 ${formatNumber(tolerance)}°）：${mismatches.slice(0, 3).join("；")}${mismatches.length > 3 ? "；..." : ""}`
    };
  }
  return { ok: true };
}

// startTrajectoryExecution - 启动轨迹执行
function startTrajectoryExecution() {
  if (trajectoryRecordState.recording) {
    elements.trajectoryStatus.textContent = "请先停止轨迹录制";
    return;
  }
  if (!trajectoryState.data) {
    elements.trajectoryStatus.textContent = "请先读取轨迹文件";
    return;
  }
  if (trajectoryState.running) {
    return; // 已在执行中
  }
  if (!commandChannel.connected) {
    elements.trajectoryStatus.textContent = "请先连接控制通道";
    return;
  }
  const startPoseCheck = validateTrajectoryStartPose(trajectoryState.data);
  if (!startPoseCheck.ok) {
    elements.trajectoryStatus.textContent = startPoseCheck.message;
    return;
  }
  // 切换到关节空间绝对位置模式（轨迹指令下挂在 joint_abs）
  setMode("joint_abs", { silent: true });
  // 初始化轨迹执行状态
  trajectoryState.running = true;
  trajectoryState.waiting = false;
  trajectoryState.currentIndex = 0;
  trajectoryState.lastSentAt = 0;
  elements.trajectoryStatus.textContent = "轨迹执行中...";
  elements.startTrajectory.textContent = "执行中";
  elements.startTrajectory.disabled = true;
  // 启动轨迹发送循环
  restartTrajectoryLoop();
}

// restartTrajectoryLoop - 启动轨迹点发送循环
function restartTrajectoryLoop() {
  if (stateRenderTimer) {
    clearInterval(stateRenderTimer);
    stateRenderTimer = null;
  }
  // 以50ms间隔检查并发送下一个轨迹点
  stateRenderTimer = setInterval(tickTrajectory, 50);
}

// tickTrajectory - 轨迹执行定时器回调，检查并发送下一个轨迹点（使用 mode=joint_abs）
function tickTrajectory() {
  if (!trajectoryState.running || !trajectoryState.data) {
    return;
  }
  // 正在等待到位反馈时不发送新点
  if (trajectoryState.waiting) {
    return;
  }
  const data = trajectoryState.data;
  // 所有轨迹点已发送完毕
  if (trajectoryState.currentIndex >= data.points.length) {
    stopTrajectoryExecution("轨迹执行完成");
    return;
  }
  // 发送当前轨迹点
  const point = data.points[trajectoryState.currentIndex];
  const tolerance = Number(elements.trajectoryTolerance.value) || 0.01;
  const fullCount = expectedFeedbackJointCount();
  const gripperVal = Number.isFinite(Number(jointValues[fullCount - 1]))
    ? Number(jointValues[fullCount - 1])
    : 0;
  // 构造关节绝对位置指令帧（mode = joint_abs）
  const frame = {
    type: "trajectory",
    mode: "joint_abs",
    robotType: elements.robotType.value,
    timestamp: Date.now(),
    file: data.fileName,
    pointIndex: trajectoryState.currentIndex,
    pointNumber: trajectoryState.currentIndex + 1,
    pointCount: data.points.length,
    jointNames: data.jointNames,
    joints: point.values,
    gripper: gripperVal,
    target: point.target,
    tolerance
  };
  if (!commandChannel.sendFrame(frame)) {
    stopTrajectoryExecution("控制通道已断开，轨迹已停止");
    return;
  }
  // 更新UI显示
  const now = Date.now();
  if (now - lastCommandViewAt > 100) {
    lastCommandViewAt = now;
    elements.lastCommand.textContent = JSON.stringify(frame, null, 2);
  }
  // 标记正在等待到位反馈
  trajectoryState.waiting = true;
  trajectoryState.lastSentAt = now;
}

// checkTrajectoryPointReached - 检查当前关节值是否到达轨迹点目标
function checkTrajectoryPointReached(currentValues) {
  if (!trajectoryState.data || !trajectoryState.waiting) {
    return;
  }
  const point = trajectoryState.data.points[trajectoryState.currentIndex];
  if (!point) {
    return;
  }
  const tolerance = Number(elements.trajectoryTolerance.value) || 0.01;
  // 使用trajectory模块的到位判断函数
  const reached = trajectoryPointReached(currentValues, point.values, tolerance);
  if (reached) {
    // 到位：前进到下一个轨迹点
    trajectoryState.currentIndex += 1;
    trajectoryState.waiting = false;
    const progress = `${trajectoryState.currentIndex}/${trajectoryState.data.points.length}`;
    elements.trajectoryStatus.textContent = `轨迹执行中 ${progress}`;
  }
}

// stopTrajectoryExecution - 停止轨迹执行
function stopTrajectoryExecution(reason) {
  trajectoryState.running = false;
  trajectoryState.waiting = false;
  // 清除轨迹定时器
  if (stateRenderTimer) {
    clearInterval(stateRenderTimer);
    stateRenderTimer = null;
  }
  // 恢复UI状态
  elements.startTrajectory.textContent = "启动轨迹";
  elements.startTrajectory.disabled = false;
  if (reason) {
    elements.trajectoryStatus.textContent = reason;
  }
}

// toggleEmergencyStop - 切换急停锁定状态
function toggleEmergencyStop() {
  emergencyLocked = !emergencyLocked;
  // 急停锁定：主端设备立即松手，防止恢复后带着旧零点继续动
  if (emergencyLocked && hapticState.engaged) {
    engageHaptic(false, { force: true });
  }
  // 更新输入控制器的锁定状态
  inputController.setLocked(emergencyLocked);
  // 更新急停按钮UI
  updateEmergencyStopUi();
  // 急停锁定时立即发送一次当前关节角度（joint_abs）；解除急停时通知网关恢复主端输出
  if (emergencyLocked && commandChannel.connected) {
    const frame = inputController.emergencyStopFrame(lastStateAt > 0 ? jointValues : null);
    commandChannel.sendFrame(frame);
    updateLastCommand(frame, true);
  } else if (!emergencyLocked && commandChannel.connected) {
    commandChannel.sendFrame({
      type: "estop_release",
      robotType: elements.robotType.value,
      timestamp: Date.now()
    });
  }
  // 停止轨迹执行
  if (emergencyLocked && trajectoryState.running) {
    stopTrajectoryExecution("急停已触发，轨迹已停止");
  }
  if (emergencyLocked && trajectoryRecordState.recording) {
    stopTrajectoryRecording("急停已触发，轨迹录制已停止");
  }
  updateRuntimeStatus();
}

// updateEmergencyStopUi - 更新急停按钮的视觉状态
function updateEmergencyStopUi() {
  elements.emergencyStop.classList.toggle("locked", emergencyLocked);
  elements.emergencyStop.textContent = emergencyLocked ? "解除急停" : "急停";
  elements.emergencyStop.setAttribute("aria-pressed", String(emergencyLocked));
}

// updateRuntimeStatus - 更新顶部运行状态栏
function updateRuntimeStatus() {
  const parts = [];
  // 机械臂类型
  parts.push(`${elements.robotType.value}功能`);
  // 控制模式
  parts.push(MODE_LABELS[controlMode] || controlMode);
  // 连接状态
  if (stateChannel.connected && commandChannel.connected) {
    parts.push("双通道已连接");
  } else if (stateChannel.connected || commandChannel.connected) {
    parts.push("部分通道已连接");
  } else {
    parts.push("未连接");
  }
  // 急停状态
  if (emergencyLocked) {
    parts.push("⚠ 急停锁定");
  }
  // 模拟状态
  if (simulationTimer) {
    parts.push("模拟中");
  }
  elements.runtimeStatus.textContent = parts.join(" · ");
}

// byId - document.getElementById的简写函数
function byId(id) {
  return document.getElementById(id);
}

// isTypingTarget - 焦点是否落在输入控件上
// 在输入框里敲空格不应该触发增量映射，所以空格监听要先过这一关
function isTypingTarget(target) {
  if (!(target instanceof Element)) {
    return false;
  }
  const tagName = target.tagName.toLowerCase();
  return target.isContentEditable
    || tagName === "input"
    || tagName === "textarea"
    || tagName === "select";
}

// clamp - 数值限幅函数，将value限制在[min, max]范围内
function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function radiansToDegrees(value) {
  return value * 180 / Math.PI;
}

function formatNumber(value) {
  const number = Number(value);
  return Number.isFinite(number) ? number.toFixed(3) : "NaN";
}
