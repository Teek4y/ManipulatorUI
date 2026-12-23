// ============================================================================
// renderer.js - Three.js 3D渲染器模块
// ============================================================================
// 本模块实现了基于Three.js的机器人3D可视化渲染器，支持：
// - URDF模型的3D渲染（STL网格、基本几何体、回退线段模式）
// - 透视/正交投影切换
// - 鼠标轨道控制（旋转、平移、缩放）
// - 场景自适应缩放与相机管理
// ============================================================================

// 从CDN导入Three.js库
import * as THREE from "https://cdn.jsdelivr.net/npm/three@0.163.0/build/three.module.js";

// 末端坐标系显示参数：
// - 修改 END_EFFECTOR_FRAME_SIZE 可调整 XYZ 坐标轴的整体长度（URDF长度单位，通常为米）。
// - 修改 END_EFFECTOR_FRAME_LINE_WIDTH 可调整轴杆粗细；该值是圆柱轴杆半径，越大线条越粗。
const END_EFFECTOR_FRAME_SIZE = 0.16;
const END_EFFECTOR_FRAME_LINE_WIDTH = 0.006;

// RobotCanvasRenderer - 机器人3D画布渲染器类
// 封装Three.js场景、相机、灯光、模型管理和交互控制
export class RobotCanvasRenderer {
  // constructor - 构造函数，初始化渲染器、场景、相机和交互
  // canvas: HTML Canvas元素
  constructor(canvas) {
    this.canvas = canvas; // 保存canvas引用
    // 创建WebGL渲染器，启用抗锯齿
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setClearColor(0x0b0f13, 1); // 设置深色背景色
    // 设置像素比，限制最大1.5以避免高DPI设备性能问题
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));

    // 创建3D场景
    this.scene = new THREE.Scene();
    // 模型组：所有机器人视觉元素的父容器
    this.modelGroup = new THREE.Group();
    this.scene.add(this.modelGroup);
    // 轨迹预览路径与半透明幽灵机械臂容器（MoveIt 风格，单次播放）
    this.trajectoryPathGroup = new THREE.Group();
    this.scene.add(this.trajectoryPathGroup);
    this.previewGroup = new THREE.Group();
    this.scene.add(this.previewGroup);

    // 创建网格辅助线（2.4单位大小，20格，主色/次色）
    this.grid = new THREE.GridHelper(2.4, 20, 0x485464, 0x303842);
    this.grid.rotation.x = Math.PI / 2; // 旋转网格使其在XY平面（URDF通常Z朝上）
    this.scene.add(this.grid);
    // 创建坐标轴辅助线（0.35单位长度）
    this.axes = new THREE.AxesHelper(0.35);
    this.scene.add(this.axes);

    // 末端坐标系使用实体轴杆绘制，以保证不同浏览器/WebGL实现下粗细都可调。
    this.endEffectorFrame = createCoordinateFrame(
      END_EFFECTOR_FRAME_SIZE,
      END_EFFECTOR_FRAME_LINE_WIDTH
    );
    this.endEffectorFrame.matrixAutoUpdate = false;
    this.endEffectorFrame.visible = false;
    this.scene.add(this.endEffectorFrame);

    // 添加半球光（天空色白色，地面色深蓝，强度1.6）
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x253040, 1.6));
    // 添加方向光作为主光源（强度1.8，从右上方照射）
    const keyLight = new THREE.DirectionalLight(0xffffff, 1.8);
    keyLight.position.set(2.4, -3.2, 4.6);
    this.scene.add(keyLight);

    // 创建透视相机（45度FOV，近裁面0.001，远裁面1000）
    this.perspectiveCamera = new THREE.PerspectiveCamera(45, 1, 0.001, 1000);
    // 创建正交相机（初始范围-1到1，近远裁面-1000到1000）
    this.orthographicCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, -1000, 1000);
    this.activeCamera = this.perspectiveCamera; // 当前激活的相机
    this.projectionMode = "perspective";        // 投影模式标识

    // 场景数据和缓存
    this.sceneData = null;       // 当前运动学场景数据（来自urdf.js）
    this.assetResolver = null;   // 网格资源解析器（用于解析package://等路径）
    this.meshCache = new Map();  // STL网格几何体缓存（filename → geometry）
    this.primitiveCache = new Map(); // 基本几何体缓存（JSON → geometry）
    this.materialCache = new Map();  // 材质缓存（颜色 → material）
    this.visualKeys = [];        // 当前视觉元素的键列表（用于判断是否需要重建）
    this.visualObjects = [];     // 当前视觉元素对应的Three.js Mesh对象
    this.fallbackSegments = null; // 回退模式的线段对象
    this.fallbackPoints = null;   // 回退模式的关节点对象
    this.needsModelRebuild = true; // 是否需要重建模型
    this.loadToken = 0;          // 异步加载令牌（用于取消过期的异步加载）

    // 轨迹预览状态
    this.previewScenes = [];
    this.previewVisualObjects = [];
    this.previewFallbackSegments = null;
    this.previewAnimRaf = 0;
    this.previewStartedAt = 0;
    this.previewDurationMs = 3000;
    this.previewCurrentIndex = 0;
    this.previewMaterial = new THREE.MeshStandardMaterial({
      color: 0xff8a2b,
      roughness: 0.45,
      metalness: 0.05,
      transparent: true,
      opacity: 0.42,
      depthWrite: false
    });
    this.previewMaterial.userData.cached = true;

    // 轨道控制参数
    this.yaw = -0.72;      // 水平旋转角度（弧度）
    this.pitch = 0.42;     // 垂直旋转角度（弧度）
    this.distance = 3;     // 相机到目标的距离（透视模式）
    this.orthoSize = 2;    // 正交相机的半高尺寸
    this.target = new THREE.Vector3(); // 相机观察目标点
    this.radius = 1;       // 场景包围球半径
    this.dragging = false;  // 是否正在拖拽
    this.dragMode = null;   // 拖拽模式：orbit（旋转）或pan（平移）
    this.lastPointer = null; // 上次指针位置
    this.fitOnNextScene = true; // 下次设置场景时是否自适应缩放

    // 监听canvas尺寸变化，自动调整渲染器
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(canvas);
    // 绑定鼠标/触摸交互事件
    this.bindPointerEvents();
    // 初始调整尺寸
    this.resize();
  }

  // setAssetResolver - 设置网格资源解析器
  // resolver: 异步函数，将URDF文件名解析为可访问的URL
  setAssetResolver(resolver) {
    // 解析器变化时需要清空网格缓存并重建模型
    if (this.assetResolver !== resolver) {
      this.disposeMeshCache();
      this.needsModelRebuild = true;
    }
    this.assetResolver = resolver;
  }

  // disposeMeshCache - 清空并释放网格几何体缓存
  disposeMeshCache() {
    for (const item of this.meshCache.values()) {
      // 只释放BufferGeometry实例（Promise不释放）
      if (item instanceof THREE.BufferGeometry) {
        item.dispose();
      }
    }
    this.meshCache.clear();
  }

  // setProjection - 切换投影模式
  // mode: "perspective"（透视）或"orthographic"（正交）
  setProjection(mode) {
    this.projectionMode = mode === "orthographic" ? "orthographic" : "perspective";
    this.activeCamera = this.projectionMode === "orthographic" ? this.orthographicCamera : this.perspectiveCamera;
    this.updateCameras(); // 更新相机参数
    this.render();        // 重新渲染
  }

  // setScene - 设置/更新运动学场景数据
  // scene: buildKinematicScene返回的场景对象
  // options: 选项
  //   fit: 是否自适应缩放
  //   rebuild: 是否强制重建模型
  setScene(scene, options = {}) {
    this.sceneData = scene; // 保存场景数据
    // 需要自适应缩放时调用fitScene
    if (options.fit || this.fitOnNextScene) {
      this.fitScene();
      this.fitOnNextScene = false;
    }
    // 判断是否需要重建3D模型（视觉元素变化时重建，否则仅更新变换）
    if (options.rebuild || this.needsModelRebuild || this.shouldRebuildModel(scene)) {
      this.rebuildModel();          // 重建3D模型
      this.ensureSceneMeshes();     // 异步加载STL网格
    } else {
      this.updateModelTransforms(); // 仅更新变换矩阵
    }
    this.updateEndEffectorFrame(); // 更新与末端关节固连的XYZ坐标系
    this.updateCameras(); // 更新相机参数
    this.render();        // 重新渲染
  }

  // resetCamera - 重置相机到默认视角
  resetCamera() {
    this.yaw = -0.72;     // 默认水平角度
    this.pitch = 0.42;    // 默认垂直角度
    this.fitOnNextScene = true; // 标记下次自适应
    if (this.sceneData) {
      this.fitScene();    // 自适应缩放到当前场景
    }
    this.updateCameras();
    this.render();
  }

  // resize - 调整渲染器和相机以适应canvas尺寸
  resize() {
    const rect = this.canvas.getBoundingClientRect();
    // 最小宽320px，最小高260px
    const width = Math.max(320, Math.floor(rect.width));
    const height = Math.max(260, Math.floor(rect.height));
    this.renderer.setSize(width, height, false); // 不设置CSS样式
    this.perspectiveCamera.aspect = width / Math.max(1, height); // 更新宽高比
    this.updateCameras();
    this.render();
  }

  // bindPointerEvents - 绑定鼠标/触摸交互事件
  // 实现轨道旋转（左键拖拽）、平移（右键拖拽）、缩放（滚轮）
  bindPointerEvents() {
    // 指针按下事件
    this.canvas.addEventListener("pointerdown", (event) => {
      // 只处理左键(0)和右键(2)
      if (event.button !== 0 && event.button !== 2) {
        return;
      }
      event.preventDefault(); // 阻止默认行为
      this.dragging = true;   // 标记开始拖拽
      this.dragMode = event.button === 2 ? "pan" : "orbit"; // 右键平移，左键旋转
      this.lastPointer = { x: event.clientX, y: event.clientY }; // 记录起始位置
      this.canvas.setPointerCapture(event.pointerId); // 捕获指针
    });

    // 指针移动事件
    this.canvas.addEventListener("pointermove", (event) => {
      if (!this.dragging || !this.lastPointer) {
        return; // 未拖拽时忽略
      }
      const dx = event.clientX - this.lastPointer.x; // 水平位移
      const dy = event.clientY - this.lastPointer.y; // 垂直位移
      if (this.dragMode === "pan") {
        this.panCamera(dx, dy); // 平移模式
      } else {
        // 轨道旋转模式：更新偏航角和俯仰角
        this.yaw -= dx * 0.008;
        this.pitch = clamp(this.pitch + dy * 0.006, -1.28, 1.28); // 限制俯仰角范围
      }
      this.lastPointer = { x: event.clientX, y: event.clientY };
      this.updateCameras();
      this.render();
    });

    // 停止拖拽的通用处理
    const stopDragging = (event) => {
      this.dragging = false;
      this.dragMode = null;
      this.lastPointer = null;
      // 释放指针捕获
      if (this.canvas.hasPointerCapture(event.pointerId)) {
        this.canvas.releasePointerCapture(event.pointerId);
      }
    };

    this.canvas.addEventListener("pointerup", stopDragging);     // 指针释放
    this.canvas.addEventListener("pointercancel", stopDragging);  // 指针取消
    this.canvas.addEventListener("contextmenu", (event) => event.preventDefault()); // 禁止右键菜单

    // 滚轮缩放事件
    this.canvas.addEventListener("wheel", (event) => {
      event.preventDefault();
      const factor = event.deltaY > 0 ? 1.12 : 0.9; // 缩放因子
      if (this.projectionMode === "orthographic") {
        // 正交模式：调整正交尺寸
        this.orthoSize = clamp(this.orthoSize * factor, this.radius * 0.08, this.radius * 80);
      } else {
        // 透视模式：调整相机距离
        this.distance = clamp(this.distance * factor, this.radius * 0.4, this.radius * 80);
      }
      this.updateCameras();
      this.render();
    }, { passive: false }); // 非被动监听器，允许preventDefault
  }

  // panCamera - 平移相机目标点
  // dx/dy: 屏幕像素位移
  panCamera(dx, dy) {
    const rect = this.canvas.getBoundingClientRect();
    const height = Math.max(1, rect.height);
    // 根据投影模式计算平移缩放比例
    const scale = this.projectionMode === "orthographic"
      ? (this.orthoSize * 2) / height  // 正交模式：基于正交尺寸
      : (2 * this.distance * Math.tan(THREE.MathUtils.degToRad(this.perspectiveCamera.fov) / 2)) / height; // 透视模式：基于FOV和距离
    // 计算相机坐标系的前方、右方、上方向量
    const forward = new THREE.Vector3().subVectors(this.target, this.activeCamera.position).normalize();
    const right = new THREE.Vector3().crossVectors(this.activeCamera.up, forward).normalize();
    const up = new THREE.Vector3().crossVectors(forward, right).normalize();
    // 沿右方和上方平移目标点
    this.target.addScaledVector(right, dx * scale);
    this.target.addScaledVector(up, dy * scale);
  }

  // fitScene - 自适应缩放场景，调整相机距离和目标点
  fitScene() {
    if (!this.sceneData?.allPoints?.length) {
      return; // 无场景数据时跳过
    }
    // 计算所有关键点的中心
    const center = averagePoint(this.sceneData.allPoints);
    this.target.set(center[0], center[1], center[2]); // 设置相机目标点
    // 计算包围球半径（中心到最远点的距离）
    this.radius = this.sceneData.allPoints.reduce((max, point) => Math.max(max, distance(point, center)), 0.35);
    this.radius = Math.max(this.radius, 0.25); // 最小半径0.25
    this.distance = this.radius * 3.4;   // 透视模式初始距离
    this.orthoSize = this.radius * 2.2;  // 正交模式初始尺寸
    // 调整网格缩放以匹配场景范围
    const extent = Math.max(1.2, this.radius * 1.6);
    this.grid.scale.set(extent / 1.2, extent / 1.2, extent / 1.2);
  }

  // updateCameras - 更新两个相机的位置和投影矩阵
  updateCameras() {
    const rect = this.canvas.getBoundingClientRect();
    const aspect = Math.max(1, rect.width) / Math.max(1, rect.height);
    // 根据偏航角和俯仰角计算相机位置（球坐标系）
    const cp = Math.cos(this.pitch);
    const position = new THREE.Vector3(
      this.target.x + this.distance * cp * Math.cos(this.yaw), // X = 目标X + 距离×cos(俯仰)×cos(偏航)
      this.target.y + this.distance * cp * Math.sin(this.yaw), // Y = 目标Y + 距离×cos(俯仰)×sin(偏航)
      this.target.z + this.distance * Math.sin(this.pitch)     // Z = 目标Z + 距离×sin(俯仰)
    );

    // 更新透视相机参数
    this.perspectiveCamera.near = Math.max(0.001, this.radius / 100); // 近裁面
    this.perspectiveCamera.far = this.radius * 100 + this.distance * 2; // 远裁面
    this.perspectiveCamera.aspect = aspect; // 宽高比
    this.perspectiveCamera.position.copy(position); // 位置
    this.perspectiveCamera.up.set(0, 0, 1);         // 上方向为Z轴
    this.perspectiveCamera.lookAt(this.target);      // 朝向目标
    this.perspectiveCamera.updateProjectionMatrix(); // 更新投影矩阵

    // 更新正交相机参数
    this.orthographicCamera.left = -this.orthoSize * aspect;   // 左边界
    this.orthographicCamera.right = this.orthoSize * aspect;   // 右边界
    this.orthographicCamera.top = this.orthoSize;              // 上边界
    this.orthographicCamera.bottom = -this.orthoSize;          // 下边界
    this.orthographicCamera.near = -this.radius * 80;          // 近裁面
    this.orthographicCamera.far = this.radius * 80;            // 远裁面
    this.orthographicCamera.position.copy(position); // 位置
    this.orthographicCamera.up.set(0, 0, 1);         // 上方向为Z轴
    this.orthographicCamera.lookAt(this.target);      // 朝向目标
    this.orthographicCamera.updateProjectionMatrix(); // 更新投影矩阵
  }

  // rebuildModel - 重建3D模型（当视觉元素变化时调用）
  rebuildModel() {
    clearGroup(this.modelGroup); // 清空模型组中的所有子对象
    this.visualObjects = [];     // 清空视觉对象列表
    this.fallbackSegments = null; // 清空回退线段
    this.fallbackPoints = null;   // 清空回退关节点
    if (!this.sceneData) {
      this.visualKeys = [];
      this.needsModelRebuild = false;
      return; // 无场景数据时跳过
    }
    // 计算当前视觉元素的键列表
    this.visualKeys = (this.sceneData.visuals || []).map((visual, index) => visualKey(visual, index));
    this.needsModelRebuild = false;

    // 遍历所有视觉元素，创建Three.js Mesh
    let renderedVisuals = 0;
    for (const [index, visual] of (this.sceneData.visuals || []).entries()) {
      const geometry = this.resolveVisualGeometry(visual); // 解析几何体
      if (!geometry) {
        continue; // 几何体不可用时跳过（如STL尚未加载）
      }
      const material = materialForColor(visual.color, this.materialCache); // 获取/创建材质
      const mesh = new THREE.Mesh(geometry, material); // 创建网格
      mesh.matrixAutoUpdate = false;                   // 禁用自动矩阵更新（手动设置）
      mesh.matrix.copy(visualModelMatrix(visual));     // 设置变换矩阵
      this.modelGroup.add(mesh);      // 添加到模型组
      this.visualObjects[index] = mesh; // 记录视觉对象
      renderedVisuals += 1;
    }

    // 无视觉元素渲染成功时，使用回退模式（线段+点）
    if (!renderedVisuals) {
      this.drawFallbackSegments();
    }
  }

  // shouldRebuildModel - 判断是否需要重建3D模型
  // 比较新旧视觉元素的键列表，检测结构变化
  shouldRebuildModel(scene) {
    const nextKeys = (scene?.visuals || []).map((visual, index) => visualKey(visual, index));
    // 键数量不同则需要重建
    if (nextKeys.length !== this.visualKeys.length) {
      return true;
    }
    // 任意键不同则需要重建
    return nextKeys.some((key, index) => key !== this.visualKeys[index]);
  }

  // updateModelTransforms - 仅更新视觉元素的变换矩阵（不重建几何体）
  updateModelTransforms() {
    if (!this.sceneData) {
      return;
    }
    // 有视觉Mesh对象时，更新每个Mesh的变换矩阵
    if (this.visualObjects.length) {
      for (const [index, visual] of (this.sceneData.visuals || []).entries()) {
        const object = this.visualObjects[index];
        if (object) {
          object.matrix.copy(visualModelMatrix(visual)); // 复制新的变换矩阵
        }
      }
      return;
    }
    // 无Mesh对象时，更新回退模式的线段和点
    this.updateFallbackSegments();
  }

  // updateEndEffectorFrame - 将坐标系固定到最后一个可动关节的子连杆
  updateEndEffectorFrame() {
    const transform = this.sceneData?.endEffectorTransform;
    if (!Array.isArray(transform) || transform.length !== 16) {
      this.endEffectorFrame.visible = false;
      return;
    }
    this.endEffectorFrame.matrix.copy(rowMajorToThree(transform));
    this.endEffectorFrame.visible = true;
  }

  // drawFallbackSegments - 绘制回退模式的线段和关节点
  // 当无STL网格可用时，用线段表示连杆连接关系，用点表示关节位置
  drawFallbackSegments() {
    const positions = [];
    // 收集所有线段的端点（pivot→to，即关节轴心→子连杆位置）
    for (const segment of this.sceneData.segments || []) {
      positions.push(...segment.pivot, ...segment.to);
    }
    if (positions.length) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
      geometry.userData.cached = false; // 标记为非缓存（可释放）
      const material = new THREE.LineBasicMaterial({ color: 0x63a4ff }); // 蓝色线段
      this.fallbackSegments = new THREE.LineSegments(geometry, material);
      this.modelGroup.add(this.fallbackSegments);
    }

    // 收集所有关节点位置
    const jointPositions = [];
    for (const joint of this.sceneData.jointPoints || []) {
      jointPositions.push(...joint.position);
    }
    if (jointPositions.length) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.Float32BufferAttribute(jointPositions, 3));
      geometry.userData.cached = false;
      // 橙色点，大小根据场景半径缩放
      const material = new THREE.PointsMaterial({ color: 0xf3b344, size: Math.max(0.015, this.radius * 0.025) });
      this.fallbackPoints = new THREE.Points(geometry, material);
      this.modelGroup.add(this.fallbackPoints);
    }
  }

  // updateFallbackSegments - 更新回退模式的线段和关节点位置
  updateFallbackSegments() {
    if (!this.fallbackSegments && !this.fallbackPoints) {
      return; // 无回退对象时跳过
    }
    // 更新线段位置
    if (this.fallbackSegments) {
      const positions = [];
      for (const segment of this.sceneData.segments || []) {
        positions.push(...segment.pivot, ...segment.to);
      }
      this.updatePositionAttribute(this.fallbackSegments.geometry, positions);
    }
    // 更新关节点位置
    if (this.fallbackPoints) {
      const positions = [];
      for (const joint of this.sceneData.jointPoints || []) {
        positions.push(...joint.position);
      }
      this.updatePositionAttribute(this.fallbackPoints.geometry, positions);
    }
  }

  // updatePositionAttribute - 更新BufferGeometry的位置属性
  // 如果数组长度匹配则原地更新，否则创建新属性
  updatePositionAttribute(geometry, positions) {
    const attribute = geometry.getAttribute("position");
    if (attribute && attribute.array.length === positions.length) {
      // 数组长度匹配，原地更新数据
      attribute.array.set(positions);
      attribute.needsUpdate = true;       // 标记需要GPU更新
      geometry.computeBoundingSphere();    // 重新计算包围球
      return;
    }
    // 数组长度不匹配，创建新的位置属性
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geometry.computeBoundingSphere();
  }

  // resolveVisualGeometry - 解析视觉元素的几何体
  // mesh类型从缓存获取STL几何体，基本几何体从缓存获取或创建
  resolveVisualGeometry(visual) {
    if (visual.geometry.type === "mesh") {
      // mesh类型：从缓存获取（可能为null如果尚未加载完成）
      const cached = this.meshCache.get(visual.geometry.filename);
      return cached instanceof THREE.BufferGeometry ? cached : null;
    }

    // 基本几何体：使用JSON序列化作为缓存键
    const key = JSON.stringify(visual.geometry);
    if (this.primitiveCache.has(key)) {
      return this.primitiveCache.get(key); // 返回缓存的几何体
    }

    // 创建新的基本几何体并缓存
    const geometry = createPrimitiveGeometry(visual.geometry);
    this.primitiveCache.set(key, geometry);
    return geometry;
  }

  // ensureSceneMeshes - 异步加载场景中所有STL网格文件
  // 使用loadToken机制避免过期加载覆盖新数据
  async ensureSceneMeshes() {
    if (!this.sceneData?.visuals?.length) {
      return; // 无视觉元素时跳过
    }
    const token = ++this.loadToken; // 递增加载令牌
    // 过滤出mesh类型的视觉元素
    const meshVisuals = this.sceneData.visuals.filter((visual) => visual.geometry?.type === "mesh");
    // 并行加载所有STL文件
    await Promise.all(meshVisuals.map((visual) => this.ensureMeshGeometry(visual.geometry.filename)));
    // 检查令牌是否仍然有效（避免过期加载触发重建）
    if (token === this.loadToken) {
      this.rebuildModel(); // 加载完成后重建模型
      if (this.previewScenes.length) {
        const lastScene = this.previewScenes[Math.min(this.previewCurrentIndex, this.previewScenes.length - 1)];
        this.rebuildPreviewModel(lastScene);
      }
      this.render();       // 重新渲染
    }
  }

  // ==================== MoveIt 风格轨迹预览（不重复播放） ====================

  setTrajectoryPreview(previewScenes) {
    this.clearTrajectoryPreview({ render: false });
    if (!Array.isArray(previewScenes) || !previewScenes.length) {
      this.render();
      return;
    }
    this.previewScenes = previewScenes;
    this.previewCurrentIndex = 0;
    this.buildTrajectoryPath(previewScenes);
    this.rebuildPreviewModel(previewScenes[0]);
    this.previewDurationMs = clamp(previewScenes.length * 140, 2000, 8000);
    this.startPreviewAnimation();
  }

  replayTrajectoryPreview() {
    if (!this.previewScenes.length) {
      return;
    }
    if (this.previewAnimRaf) {
      cancelAnimationFrame(this.previewAnimRaf);
      this.previewAnimRaf = 0;
    }
    this.applyPreviewProgress(0);
    this.startPreviewAnimation();
  }

  clearTrajectoryPreview(options = {}) {
    if (this.previewAnimRaf) {
      cancelAnimationFrame(this.previewAnimRaf);
      this.previewAnimRaf = 0;
    }
    clearGroup(this.trajectoryPathGroup);
    clearGroup(this.previewGroup);
    this.previewScenes = [];
    this.previewVisualObjects = [];
    this.previewFallbackSegments = null;
    this.previewCurrentIndex = 0;
    if (options.render !== false) {
      this.render();
    }
  }

  buildTrajectoryPath(scenes) {
    clearGroup(this.trajectoryPathGroup);
    const points = scenes
      .map((item) => item?.endEffector)
      .filter((point) => Array.isArray(point) && point.length === 3);
    if (!points.length) {
      return;
    }

    const linePositions = [];
    for (const point of points) {
      linePositions.push(point[0], point[1], point[2]);
    }
    if (points.length >= 2) {
      const lineGeo = new THREE.BufferGeometry();
      lineGeo.setAttribute("position", new THREE.Float32BufferAttribute(linePositions, 3));
      const lineMat = new THREE.LineBasicMaterial({ color: 0x20c7a4 });
      this.trajectoryPathGroup.add(new THREE.Line(lineGeo, lineMat));
    }

    const markerRadius = Math.max(0.012, this.radius * 0.022);
    const startSphere = new THREE.Mesh(
      new THREE.SphereGeometry(markerRadius, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x36d977 })
    );
    startSphere.position.set(points[0][0], points[0][1], points[0][2]);
    this.trajectoryPathGroup.add(startSphere);

    const last = points[points.length - 1];
    const endSphere = new THREE.Mesh(
      new THREE.SphereGeometry(markerRadius * 1.15, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xff6b4a })
    );
    endSphere.position.set(last[0], last[1], last[2]);
    this.trajectoryPathGroup.add(endSphere);

    if (points.length > 2) {
      const waypointGeo = new THREE.BufferGeometry();
      waypointGeo.setAttribute("position", new THREE.Float32BufferAttribute(linePositions, 3));
      const waypointMat = new THREE.PointsMaterial({ color: 0xf3b344, size: markerRadius * 1.1 });
      this.trajectoryPathGroup.add(new THREE.Points(waypointGeo, waypointMat));
    }
  }

  rebuildPreviewModel(sceneData) {
    clearGroup(this.previewGroup);
    this.previewVisualObjects = [];
    this.previewFallbackSegments = null;
    if (!sceneData) {
      return;
    }

    let rendered = 0;
    for (const [index, visual] of (sceneData.visuals || []).entries()) {
      const geometry = this.resolveVisualGeometry(visual);
      if (!geometry) {
        continue;
      }
      const mesh = new THREE.Mesh(geometry, this.previewMaterial);
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(visualModelMatrix(visual));
      mesh.renderOrder = 10;
      this.previewGroup.add(mesh);
      this.previewVisualObjects[index] = mesh;
      rendered += 1;
    }

    if (!rendered) {
      const positions = [];
      for (const segment of sceneData.segments || []) {
        positions.push(...segment.pivot, ...segment.to);
      }
      if (positions.length) {
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
        const material = new THREE.LineBasicMaterial({ color: 0xff8a2b, transparent: true, opacity: 0.75 });
        this.previewFallbackSegments = new THREE.LineSegments(geometry, material);
        this.previewGroup.add(this.previewFallbackSegments);
      }
    }
  }

  startPreviewAnimation() {
    if (this.previewScenes.length < 2) {
      this.render();
      return;
    }
    this.previewStartedAt = performance.now();
    const step = (now) => {
      if (!this.previewScenes.length) {
        this.previewAnimRaf = 0;
        return;
      }
      const elapsed = now - this.previewStartedAt;
      const t = clamp(elapsed / this.previewDurationMs, 0, 1);
      this.applyPreviewProgress(t);
      this.render();
      if (t < 1) {
        this.previewAnimRaf = requestAnimationFrame(step);
      } else {
        // 单次播放到终点后停止，不重复播放
        this.previewAnimRaf = 0;
      }
    };
    this.previewAnimRaf = requestAnimationFrame(step);
  }

  applyPreviewProgress(progress) {
    const count = this.previewScenes.length;
    if (!count) {
      return;
    }
    if (count === 1) {
      this.previewCurrentIndex = 0;
      this.applyPreviewScene(this.previewScenes[0]);
      return;
    }
    const scaled = clamp(progress, 0, 1) * (count - 1);
    const idxA = Math.min(count - 1, Math.floor(scaled));
    const idxB = Math.min(count - 1, idxA + 1);
    const alpha = scaled - idxA;
    this.previewCurrentIndex = idxB;

    const sceneA = this.previewScenes[idxA];
    const sceneB = this.previewScenes[idxB];
    if (alpha <= 0.0001 || idxA === idxB) {
      this.applyPreviewScene(sceneA);
      return;
    }

    if (this.previewVisualObjects.length) {
      const matA = new THREE.Matrix4();
      const matB = new THREE.Matrix4();
      const posA = new THREE.Vector3();
      const posB = new THREE.Vector3();
      const quatA = new THREE.Quaternion();
      const quatB = new THREE.Quaternion();
      const scaleA = new THREE.Vector3();
      const scaleB = new THREE.Vector3();
      for (let i = 0; i < (sceneA.visuals || []).length; i += 1) {
        const obj = this.previewVisualObjects[i];
        const visA = sceneA.visuals[i];
        const visB = sceneB.visuals?.[i];
        if (!obj || !visA || !visB) {
          continue;
        }
        matA.copy(visualModelMatrix(visA));
        matB.copy(visualModelMatrix(visB));
        matA.decompose(posA, quatA, scaleA);
        matB.decompose(posB, quatB, scaleB);
        posA.lerp(posB, alpha);
        quatA.slerp(quatB, alpha);
        scaleA.lerp(scaleB, alpha);
        obj.matrix.compose(posA, quatA, scaleA);
      }
      return;
    }

    if (this.previewFallbackSegments) {
      const segsA = sceneA.segments || [];
      const segsB = sceneB.segments || [];
      const positions = [];
      for (let i = 0; i < Math.min(segsA.length, segsB.length); i += 1) {
        for (let k = 0; k < 3; k += 1) {
          positions.push(segsA[i].pivot[k] + (segsB[i].pivot[k] - segsA[i].pivot[k]) * alpha);
        }
        for (let k = 0; k < 3; k += 1) {
          positions.push(segsA[i].to[k] + (segsB[i].to[k] - segsA[i].to[k]) * alpha);
        }
      }
      this.updatePositionAttribute(this.previewFallbackSegments.geometry, positions);
    }
  }

  applyPreviewScene(sceneData) {
    if (!sceneData) {
      return;
    }
    if (this.previewVisualObjects.length) {
      for (let i = 0; i < (sceneData.visuals || []).length; i += 1) {
        const obj = this.previewVisualObjects[i];
        if (obj && sceneData.visuals[i]) {
          obj.matrix.copy(visualModelMatrix(sceneData.visuals[i]));
        }
      }
      return;
    }
    if (this.previewFallbackSegments) {
      const positions = [];
      for (const segment of sceneData.segments || []) {
        positions.push(...segment.pivot, ...segment.to);
      }
      this.updatePositionAttribute(this.previewFallbackSegments.geometry, positions);
    }
  }

  // ensureMeshGeometry - 确保指定STL文件的几何体已加载
  // 支持并发调用去重（同一文件只加载一次）
  async ensureMeshGeometry(filename) {
    if (!filename || this.meshCache.has(filename)) {
      return this.meshCache.get(filename); // 已缓存或无文件名时返回
    }
    // 发起异步加载，将Promise存入缓存（防止重复加载）
    const pending = this.loadMeshGeometry(filename).catch(() => null);
    this.meshCache.set(filename, pending); // 缓存Promise
    const geometry = await pending;
    this.meshCache.set(filename, geometry); // 替换为实际几何体（或null）
    return geometry;
  }

  // loadMeshGeometry - 从资源解析器获取URL并加载STL文件
  async loadMeshGeometry(filename) {
    if (!this.assetResolver) {
      return null; // 无资源解析器时返回null
    }
    const url = await this.assetResolver(filename); // 解析文件名为URL
    if (!url || fileExtension(filename) !== "stl") {
      return null; // URL无效或非STL文件时返回null
    }
    // 使用fetch加载STL文件（禁用缓存以获取最新版本）
    const response = await fetch(url, { cache: "no-store" });
    if (!response.ok) {
      throw new Error(`mesh ${response.status}`); // HTTP错误
    }
    const buffer = await response.arrayBuffer(); // 获取二进制数据
    return stlBufferToGeometry(buffer); // 解析STL为BufferGeometry
  }

  // render - 执行一次渲染
  render() {
    this.renderer.render(this.scene, this.activeCamera);
  }
}

// ==================== 模块级辅助函数 ====================

// createCoordinateFrame - 创建红X、绿Y、蓝Z的实体箭头坐标系
function createCoordinateFrame(size, lineWidth) {
  const frame = new THREE.Group();
  const headLength = size * 0.24;
  const shaftLength = size - headLength;
  const headRadius = lineWidth * 2.2;
  const axes = [
    { direction: new THREE.Vector3(1, 0, 0), color: 0xff4d4f },
    { direction: new THREE.Vector3(0, 1, 0), color: 0x36d977 },
    { direction: new THREE.Vector3(0, 0, 1), color: 0x4f8cff }
  ];

  for (const axis of axes) {
    const group = new THREE.Group();
    const material = new THREE.MeshBasicMaterial({ color: axis.color, depthTest: false });
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(lineWidth, lineWidth, shaftLength, 12),
      material
    );
    shaft.position.y = shaftLength / 2;
    shaft.renderOrder = 20;

    const head = new THREE.Mesh(
      new THREE.ConeGeometry(headRadius, headLength, 12),
      material
    );
    head.position.y = shaftLength + headLength / 2;
    head.renderOrder = 20;
    group.add(shaft, head);
    group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis.direction);
    frame.add(group);
  }

  return frame;
}

// visualModelMatrix - 计算视觉元素的Three.js变换矩阵
// 将URDF变换矩阵转换为Three.js格式，并应用mesh缩放
function visualModelMatrix(visual) {
  const matrix = rowMajorToThree(visual.transform); // 行优先转Three.js列优先
  if (visual.geometry.type === "mesh") {
    // mesh类型需要应用缩放
    const scale = visual.geometry.scale || [1, 1, 1];
    matrix.multiply(new THREE.Matrix4().makeScale(scale[0], scale[1], scale[2]));
  }
  return matrix;
}

// rowMajorToThree - 将行优先4x4矩阵转换为Three.js Matrix4
// Three.js的Matrix4.set()接受行优先参数
function rowMajorToThree(values) {
  const matrix = new THREE.Matrix4();
  matrix.set(
    values[0], values[1], values[2], values[3],
    values[4], values[5], values[6], values[7],
    values[8], values[9], values[10], values[11],
    values[12], values[13], values[14], values[15]
  );
  return matrix;
}

// materialForColor - 根据RGBA颜色获取或创建MeshStandardMaterial
// 使用缓存避免重复创建相同颜色的材质
function materialForColor(color = [0.68, 0.74, 0.82, 1], cache = new Map()) {
  const key = color.join(","); // 颜色数组转字符串作为缓存键
  if (cache.has(key)) {
    return cache.get(key); // 返回缓存的材质
  }
  // 创建新的标准材质
  const material = new THREE.MeshStandardMaterial({
    color: new THREE.Color(color[0], color[1], color[2]), // RGB颜色
    roughness: 0.62,  // 粗糙度
    metalness: 0.05,  // 金属度
    transparent: color[3] < 1, // alpha<1时启用透明
    opacity: color[3] // 透明度
  });
  material.userData.cached = true; // 标记为缓存材质（不释放）
  cache.set(key, material);
  return material;
}

// visualKey - 生成视觉元素的唯一标识键（用于判断是否需要重建模型）
function visualKey(visual, index) {
  return JSON.stringify({
    index,                          // 视觉元素索引
    linkName: visual.linkName,      // 所属连杆名
    name: visual.name,              // 视觉名称
    geometry: visual.geometry,      // 几何描述
    color: visual.color             // RGBA颜色
  });
}

// createPrimitiveGeometry - 根据几何描述创建Three.js基本几何体
function createPrimitiveGeometry(geometry) {
  if (geometry.type === "box") {
    // 长方体
    return markCached(new THREE.BoxGeometry(geometry.size[0], geometry.size[1], geometry.size[2]));
  }
  if (geometry.type === "cylinder") {
    // 圆柱体（URDF的圆柱体沿Z轴，Three.js沿Y轴，需旋转90度）
    const cylinder = new THREE.CylinderGeometry(geometry.radius, geometry.radius, geometry.length, 32);
    cylinder.rotateX(Math.PI / 2); // 旋转使Z轴对齐
    return markCached(cylinder);
  }
  if (geometry.type === "sphere") {
    // 球体（24经线段，12纬线段）
    return markCached(new THREE.SphereGeometry(geometry.radius, 24, 12));
  }
  // 未知类型：返回小方块作为占位
  return markCached(new THREE.BoxGeometry(0.05, 0.05, 0.05));
}

// stlBufferToGeometry - 将STL二进制数据解析为Three.js BufferGeometry
function stlBufferToGeometry(buffer) {
  // 自动检测STL格式（二进制或ASCII）并解析
  const meshData = isBinaryStl(buffer) ? parseBinaryStl(buffer) : parseAsciiStl(buffer);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(meshData.positions, 3)); // 顶点位置
  geometry.setAttribute("normal", new THREE.Float32BufferAttribute(meshData.normals, 3));     // 顶点法线
  geometry.computeBoundingSphere(); // 计算包围球
  return markCached(geometry);
}

// isBinaryStl - 判断STL数据是否为二进制格式
// 二进制STL：80字节头 + 4字节面数 + 面数×50字节
function isBinaryStl(buffer) {
  if (buffer.byteLength < 84) {
    return false; // 数据太短，不可能是二进制STL
  }
  const view = new DataView(buffer);
  const faceCount = view.getUint32(80, true); // 读取面数（小端序）
  // 验证文件大小是否匹配：80(头) + 4(面数) + faceCount×50(面数据)
  return 84 + faceCount * 50 === buffer.byteLength;
}

// parseBinaryStl - 解析二进制格式STL
// 返回: { positions: Float32Array, normals: Float32Array }
function parseBinaryStl(buffer) {
  const view = new DataView(buffer);
  const faceCount = view.getUint32(80, true); // 读取面数
  const positions = new Float32Array(faceCount * 9); // 每面3顶点×3分量
  const normals = new Float32Array(faceCount * 9);   // 每面3顶点×3分量
  let offset = 84; // 跳过80字节头+4字节面数
  let out = 0;     // 输出偏移
  for (let face = 0; face < faceCount; face += 1) {
    // 读取面法线（12字节：3个float）
    const normal = normalize3([view.getFloat32(offset, true), view.getFloat32(offset + 4, true), view.getFloat32(offset + 8, true)]);
    offset += 12;
    // 读取3个顶点（每个12字节：3个float）
    for (let vertex = 0; vertex < 3; vertex += 1) {
      const point = [view.getFloat32(offset, true), view.getFloat32(offset + 4, true), view.getFloat32(offset + 8, true)];
      positions.set(point, out); // 写入顶点位置
      normals.set(normal, out);  // 写入法线（每顶点使用面法线）
      offset += 12;
      out += 3;
    }
    offset += 2; // 跳过2字节属性
  }
  return { positions, normals };
}

// parseAsciiStl - 解析ASCII格式STL
// 使用正则表达式提取所有vertex行中的坐标
function parseAsciiStl(buffer) {
  const text = new TextDecoder().decode(buffer); // 二进制转文本
  // 正则匹配vertex行：vertex x y z
  const matches = [...text.matchAll(/vertex\s+([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)\s+([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)\s+([+-]?\d*\.?\d+(?:[eE][+-]?\d+)?)/g)];
  const vertices = matches.map((match) => [Number(match[1]), Number(match[2]), Number(match[3])]);
  const positions = new Float32Array(vertices.length * 3);
  const normals = new Float32Array(vertices.length * 3);
  let out = 0;
  // 每3个顶点构成一个面
  for (let index = 0; index < vertices.length; index += 3) {
    const a = vertices[index] || [0, 0, 0];
    const b = vertices[index + 1] || a;
    const c = vertices[index + 2] || a;
    const normal = faceNormal(a, b, c); // 计算面法线
    for (const point of [a, b, c]) {
      positions.set(point, out);
      normals.set(normal, out);
      out += 3;
    }
  }
  return { positions, normals };
}

// faceNormal - 计算三角形面法线（归一化的叉积）
function faceNormal(a, b, c) {
  return normalize3(cross3(subtract3(b, a), subtract3(c, a)));
}

// subtract3 - 3D向量减法
function subtract3(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

// cross3 - 3D向量叉积
function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
}

// normalize3 - 归一化3D向量，零向量返回[0,0,1]
function normalize3(vector) {
  const length = Math.hypot(vector[0], vector[1], vector[2]);
  return length ? [vector[0] / length, vector[1] / length, vector[2] / length] : [0, 0, 1];
}

// averagePoint - 计算3D点集的中心点
function averagePoint(points) {
  const sum = points.reduce((acc, point) => {
    acc[0] += point[0];
    acc[1] += point[1];
    acc[2] += point[2];
    return acc;
  }, [0, 0, 0]);
  return sum.map((component) => component / points.length);
}

// distance - 计算两个3D点之间的欧几里得距离
function distance(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

// clearGroup - 清空Three.js Group的所有子对象，释放未缓存的几何体和材质
function clearGroup(group) {
  while (group.children.length) {
    const child = group.children.pop();
    // 释放未缓存的几何体
    if (!child.geometry?.userData?.cached) {
      child.geometry?.dispose?.();
    }
    // 释放未缓存的材质
    if (Array.isArray(child.material)) {
      child.material.forEach((material) => {
        if (!material.userData?.cached) {
          material.dispose?.();
        }
      });
    } else if (!child.material?.userData?.cached) {
      child.material?.dispose?.();
    }
  }
}

// markCached - 标记几何体为缓存（避免被clearGroup释放）
function markCached(geometry) {
  geometry.userData.cached = true;
  return geometry;
}

// fileExtension - 提取文件扩展名（小写，去除查询参数和片段）
function fileExtension(filename) {
  const clean = String(filename).split("?")[0].split("#")[0]; // 去除URL查询参数
  const index = clean.lastIndexOf(".");
  return index >= 0 ? clean.slice(index + 1).toLowerCase() : "";
}

// clamp - 数值限制在[min, max]范围内
function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}
