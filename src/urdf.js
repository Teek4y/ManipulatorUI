// ============================================================================
// urdf.js - URDF机器人模型解析与运动学场景构建模块
// ============================================================================
// 本模块实现了URDF（Unified Robot Description Format）XML文件的解析，
// 提取连杆（link）、关节（joint）、视觉（visual）等元素，
// 并基于4x4齐次变换矩阵构建完整的运动学场景树。
// ============================================================================

// MOVABLE_TYPES - 可动关节类型集合
// revolute: 旋转关节（有角度限制）
// continuous: 连续旋转关节（无角度限制）
// prismatic: 棱柱关节（直线移动）
const MOVABLE_TYPES = new Set(["revolute", "continuous", "prismatic"]);

// parseUrdf - 解析URDF XML文本，构建机器人模型数据结构
// text: URDF XML字符串
// 返回: 机器人模型对象，包含连杆、关节、运动学树等信息
export function parseUrdf(text) {
  // 使用DOMParser解析XML文本
  const doc = new DOMParser().parseFromString(text, "application/xml");
  // 检查XML解析错误
  const error = doc.querySelector("parsererror");
  if (error) {
    throw new Error("URDF XML解析失败");
  }

  // 获取robot根元素
  const robotEl = doc.querySelector("robot");
  if (!robotEl) {
    throw new Error("URDF缺少robot根节点");
  }

  // 解析所有link元素，提取名称和视觉信息
  const links = [...robotEl.querySelectorAll("link")].map((link) => ({
    name: link.getAttribute("name") || "unnamed_link", // 连杆名称
    visuals: parseVisuals(link)                         // 连杆的视觉描述列表
  }));
  // 构建连杆名称列表和按名称索引的Map
  const linkNames = links.map((link) => link.name);
  const linksByName = new Map(links.map((link) => [link.name, link]));

  // 解析所有joint元素，提取关节属性
  const joints = [...robotEl.querySelectorAll("joint")].map((jointEl, index) => {
    // 获取父连杆和子连杆名称
    const parent = jointEl.querySelector("parent")?.getAttribute("link") || "";
    const child = jointEl.querySelector("child")?.getAttribute("link") || "";
    // 获取origin元素（关节相对于父连杆的变换）
    const originEl = jointEl.querySelector("origin");
    // 获取limit元素（关节限位）
    const limitEl = jointEl.querySelector("limit");
    // 关节类型：revolute/continuous/prismatic/fixed等
    const type = jointEl.getAttribute("type") || "fixed";
    return {
      index,                                                    // 关节在列表中的索引
      name: jointEl.getAttribute("name") || `joint_${index + 1}`, // 关节名称
      type,                                                     // 关节类型
      parent,                                                   // 父连杆名称
      child,                                                    // 子连杆名称
      movable: MOVABLE_TYPES.has(type),                         // 是否为可动关节
      origin: {
        xyz: parseVector(originEl?.getAttribute("xyz"), [0, 0, 0]), // 位置偏移
        rpy: parseVector(originEl?.getAttribute("rpy"), [0, 0, 0])  // 姿态偏移（roll-pitch-yaw）
      },
      axis: normalize(parseVector(jointEl.querySelector("axis")?.getAttribute("xyz"), [1, 0, 0])), // 关节轴方向（归一化）
      limit: {
        lower: parseNumber(limitEl?.getAttribute("lower"), -Math.PI),  // 下限（弧度）
        upper: parseNumber(limitEl?.getAttribute("upper"), Math.PI),   // 上限（弧度）
        velocity: parseNumber(limitEl?.getAttribute("velocity"), 1)    // 最大速度
      }
    };
  });

  // 找出所有作为子连杆的连杆名称
  const childLinks = new Set(joints.map((joint) => joint.child).filter(Boolean));
  // 基座连杆：不出现在任何关节的child中的连杆，即运动学树的根节点
  const baseLink = linkNames.find((name) => !childLinks.has(name)) || linkNames[0] || "base_link";
  // 构建父连杆→子关节的映射表，用于运动学树遍历
  const childrenByParent = new Map();
  for (const joint of joints) {
    if (!childrenByParent.has(joint.parent)) {
      childrenByParent.set(joint.parent, []);
    }
    childrenByParent.get(joint.parent).push(joint);
  }

  // 提取可动关节列表，并分配movableIndex（在控制中的顺序索引）
  const movableJoints = joints.filter((joint) => joint.movable);
  movableJoints.forEach((joint, index) => {
    joint.movableIndex = index;
  });

  // 返回完整的机器人模型对象
  return {
    name: robotEl.getAttribute("name") || "unnamed_robot", // 机器人名称
    links,           // 所有连杆列表
    linksByName,     // 按名称索引的连杆Map
    joints,          // 所有关节列表
    movableJoints,   // 可动关节列表
    baseLink,        // 基座连杆名称
    childrenByParent // 父连杆→子关节映射
  };
}

// buildKinematicScene - 基于关节值构建运动学场景
// robot: parseUrdf返回的机器人模型
// rawJointValues: 原始关节角度值数组或命名对象
// options: 配置选项
//   jointSigns: 关节符号数组（1或-1），用于翻转关节方向
//   jointOffsets: 关节偏移数组，用于零位偏移
//   jointUnits: 输入关节角单位，"radian"或"degree"
//   baseOrientation: 基座朝向预设，调整整体坐标系
// 返回: 运动学场景对象，包含所有连杆位置、关节点、线段、视觉元素等
export function buildKinematicScene(robot, rawJointValues = [], options = {}) {
  // 获取关节符号和偏移配置
  const signs = options.jointSigns || [];
  const offsets = options.jointOffsets || [];
  const jointUnits = options.jointUnits || "radian";
  const valuesByJoint = new Map(); // 按关节名索引的实际关节值
  const motionValuesByJoint = new Map(); // 按关节名索引的URDF运动值，旋转关节使用弧度
  // 计算每个可动关节的实际值：原始值 × 符号 + 偏移
  const displayedValues = robot.movableJoints.map((joint, index) => {
    const rawValue = readJointValue(rawJointValues, joint, index); // 读取原始值
    const value = rawValue * (signs[index] ?? 1) + (offsets[index] ?? 0); // 应用符号和偏移
    valuesByJoint.set(joint.name, value); // 存入关节值映射
    motionValuesByJoint.set(joint.name, joint.type === "prismatic" ? value : angleToRadians(value, jointUnits));
    return value;
  });

  // 计算基座变换矩阵（根据baseOrientation选项调整坐标系）
  const baseTransform = baseOrientationMatrix(options.baseOrientation);
  // 初始化连杆位姿映射，基座连杆使用基座变换
  const linkPoses = new Map([[robot.baseLink, baseTransform]]);
  const segments = [];    // 连杆间线段列表（用于2D/简化渲染）
  const jointPoints = []; // 关节点列表（用于标注关节位置）
  const links = [];       // 连杆位置列表

  // walk - 递归遍历运动学树，计算每个连杆和关节的世界坐标
  function walk(parentLink, parentTransform) {
    // 计算父连杆的世界位置
    const parentPosition = transformPoint(parentTransform, [0, 0, 0]);
    links.push({ name: parentLink, position: parentPosition });

    // 遍历父连杆的所有子关节
    for (const joint of robot.childrenByParent.get(parentLink) || []) {
      // 计算关节origin变换：父变换 × 平移 × 旋转（RPY）
      const originTransform = multiply(
        parentTransform,
        multiply(translation(joint.origin.xyz), rotationFromRpy(joint.origin.rpy))
      );
      // 获取关节当前值
      const displayValue = valuesByJoint.get(joint.name) || 0;
      const value = motionValuesByJoint.get(joint.name) || 0;
      // 计算关节运动变换：棱柱关节为轴向平移，旋转关节为轴向旋转
      const motionTransform = joint.type === "prismatic"
        ? translation(joint.axis.map((component) => component * value))
        : axisRotation(joint.axis, value);
      // 子连杆变换 = origin变换 × 运动变换
      const childTransform = multiply(originTransform, motionTransform);
      // 关节轴心点（origin变换原点）
      const pivot = transformPoint(originTransform, [0, 0, 0]);
      // 子连杆世界位置
      const childPosition = transformPoint(childTransform, [0, 0, 0]);
      // 记录子连杆位姿
      linkPoses.set(joint.child, childTransform);
      // 记录关节点信息
      jointPoints.push({
        name: joint.name,
        movable: joint.movable,
        value: displayValue,
        motionValue: value,
        position: pivot
      });
      // 记录连杆间线段信息
      segments.push({
        joint,
        from: parentPosition,  // 父连杆位置
        pivot,                  // 关节轴心点
        to: childPosition,      // 子连杆位置
        value: displayValue,    // 关节当前显示值
        motionValue: value,     // URDF运动值，旋转关节为弧度
        movable: joint.movable  // 是否可动
      });
      // 递归处理子连杆的子关节
      walk(joint.child, childTransform);
    }
  }

  // 从基座开始遍历运动学树
  walk(robot.baseLink, baseTransform);

  // 计算所有视觉元素的世界变换
  const visuals = [];
  for (const link of robot.links) {
    const linkPose = linkPoses.get(link.name);
    if (!linkPose) {
      continue; // 跳过没有位姿的连杆
    }
    for (const visual of link.visuals || []) {
      // 视觉变换 = 连杆变换 × 视觉origin平移 × 视觉origin旋转
      const visualTransform = multiply(
        linkPose,
        multiply(translation(visual.origin.xyz), rotationFromRpy(visual.origin.rpy))
      );
      visuals.push({
        ...visual,           // 保留原始视觉属性（几何、颜色等）
        linkName: link.name, // 所属连杆名
        transform: visualTransform,   // 世界变换矩阵
        position: transformPoint(visualTransform, [0, 0, 0]) // 世界位置
      });
    }
  }

  // 收集所有关键点（用于计算场景包围盒）
  const allPoints = [
    ...links.map((link) => link.position),           // 连杆位置
    ...jointPoints.map((joint) => joint.position),    // 关节点位置
    ...segments.map((segment) => segment.to),         // 线段终点
    ...visuals.map((visual) => visual.position)       // 视觉元素位置
  ];

  // 末端坐标系绑定到最后一个可动关节的子连杆，因此会随末端关节同步运动。
  const endEffectorLink = robot.movableJoints[robot.movableJoints.length - 1]?.child || robot.baseLink;
  const endEffectorTransform = linkPoses.get(endEffectorLink) || baseTransform;
  const endEffector = transformPoint(endEffectorTransform, [0, 0, 0]);

  // 返回完整的运动学场景对象
  return {
    robotName: robot.name,             // 机器人名称
    baseLink: robot.baseLink,          // 基座连杆名
    movableJoints: robot.movableJoints, // 可动关节列表
    displayedValues,                    // 显示用的关节值数组
    links,                             // 连杆位置列表
    jointPoints,                       // 关节点列表
    segments,                          // 线段列表
    visuals,                           // 视觉元素列表
    linkPoses,                         // 连杆位姿映射
    allPoints,                         // 所有关键点
    endEffectorLink,                   // 末端关节固连的子连杆名称
    endEffectorTransform,              // 末端关节固连坐标系的世界变换矩阵
    endEffector                        // 末端坐标系原点位置
  };
}

// parseVisuals - 解析link元素中的所有visual子元素
function parseVisuals(linkEl) {
  return childElements(linkEl, "visual").map((visualEl, index) => {
    const originEl = firstChild(visualEl, "origin");   // visual的origin元素
    const materialEl = firstChild(visualEl, "material"); // visual的material元素
    return {
      // 视觉名称：优先使用XML属性，否则自动生成
      name: visualEl.getAttribute("name") || `${linkEl.getAttribute("name") || "link"}_visual_${index + 1}`,
      origin: {
        xyz: parseVector(originEl?.getAttribute("xyz"), [0, 0, 0]), // 位置偏移
        rpy: parseVector(originEl?.getAttribute("rpy"), [0, 0, 0])  // 姿态偏移
      },
      geometry: parseGeometry(firstChild(visualEl, "geometry")), // 几何描述
      color: parseMaterialColor(materialEl)                      // RGBA颜色
    };
  }).filter((visual) => visual.geometry); // 过滤掉无几何描述的visual
}

// parseGeometry - 解析geometry元素，支持mesh/box/cylinder/sphere四种类型
function parseGeometry(geometryEl) {
  if (!geometryEl) {
    return null; // 无geometry元素
  }

  // mesh类型：外部网格文件（STL/DAE等）
  const meshEl = firstChild(geometryEl, "mesh");
  if (meshEl) {
    return {
      type: "mesh",
      filename: meshEl.getAttribute("filename") || "",   // 网格文件路径
      scale: parseVector(meshEl.getAttribute("scale"), [1, 1, 1]) // 缩放比例
    };
  }

  // box类型：长方体
  const boxEl = firstChild(geometryEl, "box");
  if (boxEl) {
    return { type: "box", size: parseVector(boxEl.getAttribute("size"), [0.1, 0.1, 0.1]) }; // 尺寸
  }

  // cylinder类型：圆柱体
  const cylinderEl = firstChild(geometryEl, "cylinder");
  if (cylinderEl) {
    return {
      type: "cylinder",
      radius: parseNumber(cylinderEl.getAttribute("radius"), 0.05), // 半径
      length: parseNumber(cylinderEl.getAttribute("length"), 0.1)    // 长度
    };
  }

  // sphere类型：球体
  const sphereEl = firstChild(geometryEl, "sphere");
  if (sphereEl) {
    return { type: "sphere", radius: parseNumber(sphereEl.getAttribute("radius"), 0.05) }; // 半径
  }

  return null; // 未知几何类型
}

// parseMaterialColor - 解析material元素的RGBA颜色
// 默认颜色为浅灰蓝色 [0.68, 0.74, 0.82, 1]
function parseMaterialColor(materialEl) {
  const color = firstChild(materialEl, "color")?.getAttribute("rgba");
  if (!color) {
    return [0.68, 0.74, 0.82, 1]; // 无颜色信息时使用默认色
  }
  const values = color.trim().split(/\s+/).map(Number);
  // 确保RGBA四个分量有效，alpha默认1，其他默认0.7
  return [0, 1, 2, 3].map((index) =>
    Number.isFinite(values[index]) ? values[index] : (index === 3 ? 1 : 0.7)
  );
}

// childElements - 获取父元素下指定标签名的所有直接子元素
function childElements(parent, tagName) {
  if (!parent) {
    return [];
  }
  const expected = tagName.toLowerCase();
  return [...parent.children].filter((child) => child.tagName.toLowerCase() === expected);
}

// firstChild - 获取父元素下指定标签名的第一个直接子元素
function firstChild(parent, tagName) {
  return childElements(parent, tagName)[0] || null;
}

// readJointValue - 从关节值数组或对象中读取指定关节的值
// 支持数组格式（按索引）和对象格式（按关节名或jointN别名）
function readJointValue(values, joint, index) {
  if (Array.isArray(values)) {
    return Number(values[index]) || 0; // 数组格式：按索引读取
  }
  if (values && typeof values === "object") {
    // 对象格式：按关节名 > jointN > JointN 优先级读取
    return Number(values[joint.name] ?? values[`joint${index + 1}`] ?? values[`Joint${index + 1}`]) || 0;
  }
  return 0; // 无效输入返回0
}

function angleToRadians(value, units) {
  return units === "degree" ? value * Math.PI / 180 : value;
}

// parseVector - 解析空格分隔的3D向量字符串，失败时使用fallback
function parseVector(value, fallback) {
  if (!value) {
    return [...fallback]; // 无值时返回fallback的副本
  }
  const parsed = value.trim().split(/\s+/).map(Number);
  // 确保前3个分量有效
  return [0, 1, 2].map((index) =>
    Number.isFinite(parsed[index]) ? parsed[index] : fallback[index]
  );
}

// parseNumber - 解析数值，失败时使用fallback
function parseNumber(value, fallback) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

// normalize - 归一化3D向量
function normalize(vector) {
  const length = Math.hypot(vector[0], vector[1], vector[2]) || 1; // 避免除以0
  return vector.map((component) => component / length);
}

// ==================== 4x4齐次变换矩阵运算 ====================
// 矩阵采用行优先存储：[m00,m01,m02,m03, m10,m11,m12,m13, m20,m21,m22,m23, m30,m31,m32,m33]

// identity - 4x4单位矩阵
function identity() {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
  ];
}

// translation - 构建4x4平移矩阵
function translation([x, y, z]) {
  return [
    1, 0, 0, x,
    0, 1, 0, y,
    0, 0, 1, z,
    0, 0, 0, 1
  ];
}

// rotationX - 绕X轴旋转矩阵
function rotationX(angle) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return [
    1, 0, 0, 0,
    0, c, -s, 0,
    0, s, c, 0,
    0, 0, 0, 1
  ];
}

// rotationY - 绕Y轴旋转矩阵
function rotationY(angle) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return [
    c, 0, s, 0,
    0, 1, 0, 0,
    -s, 0, c, 0,
    0, 0, 0, 1
  ];
}

// rotationZ - 绕Z轴旋转矩阵
function rotationZ(angle) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return [
    c, -s, 0, 0,
    s, c, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
  ];
}

// rotationFromRpy - 从Roll-Pitch-Yaw欧拉角构建旋转矩阵
// 旋转顺序：Z(yaw) → Y(pitch) → X(roll)
function rotationFromRpy([roll, pitch, yaw]) {
  return multiply(multiply(rotationZ(yaw), rotationY(pitch)), rotationX(roll));
}

// axisRotation - 绕任意轴旋转的4x4矩阵（Rodrigues旋转公式）
function axisRotation([x, y, z], angle) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    t * x * x + c,     t * x * y - s * z, t * x * z + s * y, 0,
    t * x * y + s * z, t * y * y + c,     t * y * z - s * x, 0,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c,     0,
    0,                 0,                 0,                 1
  ];
}

// multiply - 4x4矩阵乘法
function multiply(a, b) {
  const out = new Array(16).fill(0);
  for (let row = 0; row < 4; row += 1) {
    for (let column = 0; column < 4; column += 1) {
      for (let index = 0; index < 4; index += 1) {
        out[row * 4 + column] += a[row * 4 + index] * b[index * 4 + column];
      }
    }
  }
  return out;
}

// transformPoint - 使用4x4变换矩阵变换3D点
// 只使用旋转和平移部分，忽略透视
function transformPoint(matrix, [x, y, z]) {
  return [
    matrix[0] * x + matrix[1] * y + matrix[2] * z + matrix[3],   // X分量
    matrix[4] * x + matrix[5] * y + matrix[6] * z + matrix[7],   // Y分量
    matrix[8] * x + matrix[9] * y + matrix[10] * z + matrix[11]  // Z分量
  ];
}

// baseOrientationMatrix - 根据基座朝向预设返回初始变换矩阵
// 用于调整URDF坐标系到世界坐标系的映射
function baseOrientationMatrix(orientation) {
  switch (orientation) {
    case "base-z-to-x-pos":   // Z轴朝正X方向
      return rotationY(Math.PI / 2);
    case "base-z-to-x-neg":   // Z轴朝负X方向
      return rotationY(-Math.PI / 2);
    case "base-z-to-y-pos":   // Z轴朝正Y方向
      return rotationX(-Math.PI / 2);
    case "base-z-to-y-neg":   // Z轴朝负Y方向
      return rotationX(Math.PI / 2);
    case "base-z-to-z-neg":   // Z轴朝负Z方向（翻转）
      return rotationX(Math.PI);
    case "base-z-to-z-pos":   // Z轴朝正Z方向（默认）
    case "x-forward-z-up":    // X前Z上
    case "y-forward-z-up":    // Y前Z上
    case "x-forward-y-up":    // X前Y上
    case "x-backward-z-up":   // X后Z上
    default:
      return identity();      // 其他情况使用单位矩阵
  }
}
