// ============================================================================
// trajectory.js - 轨迹文件管理与解析模块
// ============================================================================
// 本模块实现了机械臂轨迹文件的管理功能，包括：
// - 轨迹文件列表获取（从服务器目录列表解析）
// - 轨迹文件加载与CSV格式解析
// - 轨迹点到位判断（容差比较）
// - 关节名别名匹配（支持多种命名风格）
// ============================================================================

// TRAJECTORY_ROOT - 轨迹文件根目录路径
const TRAJECTORY_ROOT = "trajectory";

function normalizeArmType(robotType) {
  return String(robotType) === "5" ? "5" : "7";
}

function trajectoryFolderForArm(robotType) {
  return `${TRAJECTORY_ROOT}/arm${normalizeArmType(robotType)}`;
}

// listTrajectoryFiles - 获取指定机械臂（arm5 / arm7）下可用的轨迹文件列表（.txt / .csv）
export async function listTrajectoryFiles(robotType = "7") {
  const arm = normalizeArmType(robotType);
  try {
    const apiResponse = await fetch(`/api/trajectories?arm=${encodeURIComponent(arm)}&_v=${Date.now()}`, {
      cache: "no-store"
    });
    if (apiResponse.ok) {
      const result = await apiResponse.json();
      if (result?.ok && Array.isArray(result.files)) {
        return result.files;
      }
    }
  } catch {
    // 回退到目录列表解析
  }

  try {
    const folder = trajectoryFolderForArm(arm);
    const response = await fetch(`${folder}/?_v=${Date.now()}`, { cache: "no-store" });
    if (!response.ok) {
      throw new Error(`HTTP ${response.status}`);
    }
    const html = await response.text();
    return parseDirectoryListing(html);
  } catch {
    return [];
  }
}

// loadTrajectoryFile - 从对应机械臂目录加载并解析轨迹文件（支持 .txt / .csv）
export async function loadTrajectoryFile(fileName, robot, robotType) {
  const safeName = normalizeFileName(fileName);
  const folder = trajectoryFolderForArm(robotType);
  const response = await fetch(`${folder}/${encodeURIComponent(safeName)}?_v=${Date.now()}`, { cache: "no-store" });
  if (!response.ok) {
    throw new Error(`轨迹文件读取失败: HTTP ${response.status}`);
  }
  const text = await response.text();
  return parseTrajectoryText(text, safeName, robot, robotType);
}

// 将录制数据保存到对应机械臂的 trajectory/arm5 或 trajectory/arm7 目录。该接口由 ui_server.py 提供。
export async function saveTrajectoryFile(fileName, text, robotType = "7") {
  const arm = normalizeArmType(robotType);
  const response = await fetch("/api/trajectory", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ fileName, text, arm })
  });
  const result = await response.json().catch(() => ({}));
  if (!response.ok || !result.ok) {
    throw new Error(result.error || `轨迹文件保存失败: HTTP ${response.status}`);
  }
  return result.fileName;
}

// 录制文件沿用现有轨迹格式：首行为关节名，第二行为起始姿态；.csv 用逗号分隔，.txt 用制表符分隔。
export function serializeTrajectoryRecording(jointNames, samples, fileName = "") {
  if (!Array.isArray(jointNames) || !jointNames.length) {
    throw new Error("缺少轨迹关节名");
  }
  if (!Array.isArray(samples) || !samples.length) {
    throw new Error("没有可保存的轨迹采样点");
  }
  const delimiter = String(fileName || "").trim().toLowerCase().endsWith(".csv") ? "," : "\t";
  const rows = [jointNames.join(delimiter)];
  for (const sample of samples) {
    if (!Array.isArray(sample) || sample.length !== jointNames.length || sample.some((value) => !Number.isFinite(Number(value)))) {
      throw new Error("轨迹采样数据不完整");
    }
    rows.push(sample.map(formatTrajectoryValue).join(delimiter));
  }
  return `${rows.join("\n")}\n`;
}

// trajectoryPointReached - 判断机械臂是否到达轨迹目标点
// currentValues: 当前关节角度数组
// targetValues: 目标关节角度数组
// tolerance: 到位容差（弧度）
// 返回: true表示所有关节都在容差范围内
export function trajectoryPointReached(currentValues, targetValues, tolerance) {
  // 校验输入有效性
  if (!currentValues?.length || !targetValues?.length) {
    return false;
  }
  // 当前关节数不能少于目标关节数
  if (currentValues.length < targetValues.length) {
    return false;
  }
  const count = targetValues.length;
  // 逐关节比较偏差是否在容差范围内
  for (let index = 0; index < count; index += 1) {
    const current = Number(currentValues[index]);
    const target = Number(targetValues[index]);
    // 数值无效时判定未到位
    if (!Number.isFinite(current) || !Number.isFinite(target)) {
      return false;
    }
    // 偏差超过容差时判定未到位
    if (Math.abs(current - target) > tolerance) {
      return false;
    }
  }
  return true; // 所有关节都在容差范围内
}

// parseDirectoryListing - 从HTML目录列表中提取 .txt / .csv 文件名
function parseDirectoryListing(html) {
  const doc = new DOMParser().parseFromString(html, "text/html");
  const files = [...doc.querySelectorAll("a")]
    .map((anchor) => decodeURIComponentSafe(anchor.getAttribute("href") || ""))
    .map((href) => href.split("?")[0].split("#")[0].replace(/^\.?\//, ""))
    .filter((href) => {
      const lower = href.toLowerCase();
      return href && !href.includes("/") && (lower.endsWith(".txt") || lower.endsWith(".csv"));
    });
  return [...new Set(files)].sort((left, right) => left.localeCompare(right, "zh-Hans-CN"));
}

// parseTrajectoryText - 解析轨迹文本内容（支持 N-1 列或全 N 列，支持 txt/csv）
function parseTrajectoryText(text, fileName, robot, robotType) {
  const lines = String(text || "")
    .split(/\r?\n/)
    .map((line) => line.trim())
    .filter((line) => line && !line.startsWith("#"));

  if (lines.length < 2) {
    throw new Error("轨迹文件至少需要表头和一行起始姿态");
  }

  const header = splitRow(lines[0]);
  if (!header.length) {
    throw new Error("轨迹文件表头为空");
  }

  const baseCount = expectedTrajectoryJointCount(robotType); // 6 (arm7) 或 4 (arm5)
  const fullCount = normalizeArmType(robotType) === "7" ? 7 : 5;
  const expectedCount = header.length === fullCount ? fullCount : baseCount;

  if (robot.movableJoints.length < expectedCount) {
    throw new Error(`当前URDF可动关节数不足: 轨迹需要 ${expectedCount} 个关节，URDF仅有 ${robot.movableJoints.length} 个`);
  }

  const trajectoryJoints = robot.movableJoints.slice(0, expectedCount);
  const jointMap = buildJointMap(trajectoryJoints);
  const columnMap = header.map((name) => jointMap.get(normalizeJointName(name)) ?? -1);
  const unknownColumns = header.filter((name, index) => columnMap[index] < 0);
  if (unknownColumns.length) {
    throw new Error(`轨迹表头包含无法匹配的关节: ${unknownColumns.join(", ")}`);
  }

  const coveredJoints = new Set(columnMap.filter((index) => index >= 0));
  if (coveredJoints.size !== columnMap.length) {
    throw new Error("轨迹表头存在重复关节");
  }

  const missingJoints = trajectoryJoints
    .map((joint, index) => ({ name: joint.name, index }))
    .filter((joint) => !coveredJoints.has(joint.index));
  if (missingJoints.length) {
    throw new Error(`轨迹表头缺少关节: ${missingJoints.map((joint) => joint.name).join(", ")}`);
  }

  if (columnMap.length !== expectedCount) {
    throw new Error(`${trajectoryRobotLabel(robotType)}轨迹每行必须包含 ${baseCount} 或 ${fullCount} 个关节期望位置，当前表头为 ${columnMap.length} 列`);
  }

  const rows = lines.slice(1).map((line, lineIndex) => {
    const cells = splitRow(line);
    if (cells.length !== columnMap.length) {
      throw new Error(`第 ${lineIndex + 2} 行列数不匹配: 需要 ${columnMap.length} 列，实际 ${cells.length} 列`);
    }
    const values = new Array(expectedCount).fill(undefined);
    for (let column = 0; column < cells.length; column += 1) {
      const jointIndex = columnMap[column];
      const value = Number(cells[column]);
      if (!Number.isFinite(value)) {
        throw new Error(`第 ${lineIndex + 2} 行存在非数字角度: ${cells[column]}`);
      }
      values[jointIndex] = value;
    }
    const missingValue = values.findIndex((value) => value === undefined);
    if (missingValue >= 0) {
      throw new Error(`第 ${lineIndex + 2} 行缺少关节角度: ${trajectoryJoints[missingValue].name}`);
    }
    return {
      line: lineIndex + 2,
      values,
      target: Object.fromEntries(trajectoryJoints.map((joint, index) => [joint.name, values[index]]))
    };
  });

  const [startPoint, ...points] = rows;

  return {
    fileName,
    header,
    robotType: normalizeArmType(robotType),
    expectedCount,
    jointCount: expectedCount,
    startPoint,
    pointCount: points.length,
    jointIndexes: trajectoryJoints.map((joint) => joint.movableIndex ?? robot.movableJoints.indexOf(joint)),
    jointNames: trajectoryJoints.map((joint) => joint.name),
    points
  };
}

// expectedTrajectoryJointCount - 根据机器人类型返回轨迹期望的关节数
// "7"（七功能机械臂）需要6个关节，其他（五功能）需要4个关节
export function expectedTrajectoryJointCount(robotType) {
  return String(robotType) === "7" ? 6 : 4;
}

// trajectoryRobotLabel - 根据机器人类型返回中文名称
function trajectoryRobotLabel(robotType) {
  return String(robotType) === "7" ? "七功能机械臂" : "五功能机械臂";
}

// buildJointMap - 构建关节名别名→索引的映射表
// 支持多种命名风格：joint1/Joint1/j1/J1/joint_1等
function buildJointMap(joints) {
  const map = new Map();
  joints.forEach((joint, index) => {
    // 为每个关节注册多个别名
    const aliases = [
      joint.name,            // URDF原始关节名
      `joint${index + 1}`,   // joint1, joint2, ...
      `Joint${index + 1}`,   // Joint1, Joint2, ...
      `j${index + 1}`,       // j1, j2, ...
      `J${index + 1}`,       // J1, J2, ...
      `joint_${index + 1}`,  // joint_1, joint_2, ...
      `Joint_${index + 1}`,  // Joint_1, Joint_2, ...
      `${index + 1}`         // 纯数字: 1, 2, ...
    ];
    // 所有别名都映射到同一个索引
    aliases.forEach((alias) => map.set(normalizeJointName(alias), index));
  });
  return map;
}

// splitRow - 分割CSV行，支持空格/逗号/分号/制表符分隔
function splitRow(line) {
  return line.split(/[\s,;，；\t]+/).map((item) => item.trim()).filter(Boolean);
}

// normalizeFileName - 规范化文件名，提取最后一个路径段
function normalizeFileName(fileName) {
  return String(fileName || "").split(/[\\/]/).pop();
}

function formatTrajectoryValue(value) {
  return Number(value).toFixed(6).replace(/\.?0+$/, "");
}

// normalizeJointName - 规范化关节名，用于别名匹配
// 转小写、去除空格/下划线/连字符
function normalizeJointName(name) {
  return String(name || "").trim().toLowerCase().replace(/[\s_-]+/g, "");
}

// decodeURIComponentSafe - 安全的URL解码，失败时返回原值
function decodeURIComponentSafe(value) {
  try {
    return decodeURIComponent(value);
  } catch {
    return value; // 编码格式错误时返回原值
  }
}
