// ============================================================================
// meshAssets.js - 网格资源管理模块
// ============================================================================
// 本模块实现了URDF模型中网格文件（STL等）的资源解析功能，支持：
// - 本地文件夹加载（通过File System Access API）
// - 远程静态资源加载（通过URL）
// - package://和file://协议解析
// - 资源URL缓存与释放
// ============================================================================

// URDF_EXTENSIONS - URDF文件扩展名集合
const URDF_EXTENSIONS = new Set(["urdf", "xml"]);
// MESH_EXTENSIONS - 网格文件扩展名集合
const MESH_EXTENSIONS = new Set(["stl"]);

// collectRobotFolder - 收集本地文件夹中的机器人模型文件
// directoryHandle: File System Access API的目录句柄
// 返回: 包含目录名、文件列表、URDF入口、网格入口和资源解析器的对象
export async function collectRobotFolder(directoryHandle) {
  const entries = []; // 收集所有文件条目
  await walkDirectory(directoryHandle, "", entries); // 递归遍历目录
  // 筛选URDF文件和网格文件
  const urdfEntries = entries.filter((entry) => URDF_EXTENSIONS.has(extension(entry.name)));
  const meshEntries = entries.filter((entry) => MESH_EXTENSIONS.has(extension(entry.name)));
  // 选择最佳的URDF文件
  const urdfEntry = selectUrdfEntry(urdfEntries);
  if (!urdfEntry) {
    // 无URDF文件时返回不完整的结果
    return { directoryName: directoryHandle.name, entries, meshEntries, urdfEntry: null, resolver: null };
  }
  // 返回完整结果，包含资源解析器
  return {
    directoryName: directoryHandle.name,
    entries,
    meshEntries,
    urdfEntry,
    resolver: createFolderAssetResolver(entries, directoryHandle.name)
  };
}

// createStaticAssetResolver - 创建远程静态资源解析器
// rootUrl: 资源根URL（如"https://example.com/models"）
// packageName: ROS包名（用于去除package://路径中的包名前缀）
// options: 选项
//   cacheKey: 缓存键（添加到URL查询参数中防止缓存）
// 返回: 异步资源解析器函数，带dispose方法
export function createStaticAssetResolver(rootUrl, packageName = "", options = {}) {
  // 规范化根URL：反斜杠转正斜杠，去除尾部斜杠
  const normalizedRoot = String(rootUrl || "").replaceAll("\\", "/").replace(/\/+$/, "");
  // 规范化包名：反斜杠转正斜杠，去除首尾斜杠
  const normalizedPackage = String(packageName || "").replaceAll("\\", "/").replace(/^\/+|\/+$/g, "");
  const cacheKey = options.cacheKey || ""; // 缓存键
  // 资源解析器函数
  const resolver = async (rawFilename) => {
    const path = staticAssetPath(rawFilename, normalizedPackage); // 解析资源路径
    return path ? appendCacheKey(`${normalizedRoot}/${encodePath(path)}`, cacheKey) : null; // 拼接完整URL
  };
  resolver.dispose = () => {}; // 静态资源无需释放
  return resolver;
}

// walkDirectory - 递归遍历目录，收集所有文件条目
// directoryHandle: 目录句柄
// prefix: 当前相对路径前缀
// entries: 收集的文件条目数组
async function walkDirectory(directoryHandle, prefix, entries) {
  for await (const [name, handle] of directoryHandle.entries()) {
    const relativePath = prefix ? `${prefix}/${name}` : name; // 构建相对路径
    if (handle.kind === "directory") {
      // 递归遍历子目录
      await walkDirectory(handle, relativePath, entries);
    } else if (handle.kind === "file") {
      // 收集文件条目
      entries.push({ name, relativePath, handle });
    }
  }
}

// selectUrdfEntry - 从多个URDF文件中选择最佳的一个
// 评分策略：优先选择.urdf扩展名、在urdf/目录下、不在backup/old目录下、路径较短
function selectUrdfEntry(entries) {
  if (!entries.length) {
    return null;
  }
  // 为每个URDF文件计算评分
  const scored = entries.map((entry) => {
    const path = normalizePath(entry.relativePath);
    let score = path.endsWith(".urdf") ? 0 : 10; // .urdf扩展名优先（0分），.xml次之（10分）
    if (path.includes("/urdf/")) {
      score -= 4; // 在urdf/目录下加分
    }
    if (path.includes("backup") || path.includes("old")) {
      score += 8; // backup/old目录下减分
    }
    score += path.split("/").length; // 路径层级越深分数越高
    score += path.length / 1000;     // 路径越长分数越高
    return { entry, score };
  });
  // 按评分升序排序，选择评分最低（最优）的
  scored.sort((left, right) => left.score - right.score);
  return scored[0].entry;
}

// createFolderAssetResolver - 创建本地文件夹资源解析器
// entries: 文件条目列表
// rootName: 根目录名
// 返回: 异步资源解析器函数，带dispose方法用于释放ObjectURL
function createFolderAssetResolver(entries, rootName) {
  const byPath = new Map(); // 按规范化相对路径索引
  const byName = new Map(); // 按规范化文件名索引
  const urlCache = new Map(); // ObjectURL缓存（relativePath → objectURL）

  // 构建索引
  for (const entry of entries) {
    const normalizedPath = normalizePath(entry.relativePath);
    byPath.set(normalizedPath, entry);
    byName.set(normalizePath(entry.name), entry);
  }

  // 资源解析器函数
  const resolver = async (rawFilename) => {
    const entry = resolveEntry(rawFilename, byPath, byName, rootName); // 查找文件条目
    if (!entry) {
      return null; // 未找到文件
    }
    // 创建或复用ObjectURL
    if (!urlCache.has(entry.relativePath)) {
      const file = await entry.handle.getFile(); // 读取文件
      urlCache.set(entry.relativePath, URL.createObjectURL(file)); // 创建ObjectURL
    }
    return urlCache.get(entry.relativePath); // 返回缓存的ObjectURL
  };

  // 释放所有ObjectURL
  resolver.dispose = () => {
    for (const url of urlCache.values()) {
      URL.revokeObjectURL(url); // 释放ObjectURL
    }
    urlCache.clear();
  };

  return resolver;
}

// resolveEntry - 根据原始文件名查找文件条目
// 按优先级尝试多种路径匹配策略
function resolveEntry(rawFilename, byPath, byName, rootName) {
  // 生成候选路径列表
  const candidates = filenameCandidates(rawFilename, rootName);
  // 优先按完整路径匹配
  for (const candidate of candidates) {
    if (byPath.has(candidate)) {
      return byPath.get(candidate);
    }
  }

  // 按文件名匹配
  const basename = candidates.map((candidate) => candidate.split("/").pop()).find(Boolean);
  if (basename && byName.has(basename)) {
    return byName.get(basename);
  }

  // 按路径后缀匹配
  for (const [path, entry] of byPath) {
    if (basename && path.endsWith(`/${basename}`)) {
      return entry;
    }
  }
  return null; // 未找到
}

// filenameCandidates - 根据原始文件名生成候选路径列表
// 处理package://、file://、相对路径等多种格式
function filenameCandidates(rawFilename, rootName) {
  const raw = normalizePath(String(rawFilename || "").trim());
  if (!raw) {
    return []; // 空文件名
  }

  const candidates = new Set();
  addCandidate(candidates, raw);                                    // 原始路径
  addCandidate(candidates, raw.replace(/^file:\/\/+/, ""));         // 去除file://前缀
  addCandidate(candidates, raw.replace(/^\.?\//, ""));              // 去除./前缀

  // 处理package://协议：去除package://包名/前缀
  if (raw.startsWith("package://")) {
    const withoutScheme = raw.slice("package://".length);
    addCandidate(candidates, withoutScheme);                        // package://后的完整路径
    const slash = withoutScheme.indexOf("/");
    if (slash >= 0) {
      addCandidate(candidates, withoutScheme.slice(slash + 1));     // 去除包名后的路径
    }
  }

  // 如果有根目录名，尝试去除根目录前缀
  if (rootName) {
    const normalizedRoot = normalizePath(rootName);
    for (const candidate of [...candidates]) {
      if (candidate.startsWith(`${normalizedRoot}/`)) {
        addCandidate(candidates, candidate.slice(normalizedRoot.length + 1));
      }
    }
  }

  return [...candidates];
}

// addCandidate - 添加规范化后的候选路径到集合
function addCandidate(candidates, value) {
  const normalized = normalizePath(value).replace(/^\/+/, ""); // 规范化并去除前导斜杠
  if (normalized) {
    candidates.add(decodeURIComponentSafe(normalized)); // 安全URL解码后添加
  }
}

// normalizePath - 规范化路径：反斜杠转正斜杠、合并多余斜杠、转小写
function normalizePath(path) {
  return String(path || "").replaceAll("\\", "/").replace(/\/+/g, "/").toLowerCase();
}

// extension - 提取文件扩展名（小写）
function extension(name) {
  const clean = String(name).split("?")[0].split("#")[0]; // 去除URL查询参数和片段
  const index = clean.lastIndexOf(".");
  return index >= 0 ? clean.slice(index + 1).toLowerCase() : "";
}

// decodeURIComponentSafe - 安全的URL解码，失败时返回原值
function decodeURIComponentSafe(value) {
  try {
    return decodeURIComponent(value);
  } catch {
    return value;
  }
}

// staticAssetPath - 解析静态资源路径
// 处理package://和file://协议，去除包名前缀
function staticAssetPath(rawFilename, packageName) {
  let path = String(rawFilename || "").trim().replaceAll("\\", "/");
  if (!path) {
    return ""; // 空路径
  }

  // 处理package://协议：去除包名
  if (path.startsWith("package://")) {
    path = path.slice("package://".length);
    const slash = path.indexOf("/");
    path = slash >= 0 ? path.slice(slash + 1) : path; // 去除包名部分
  } else if (path.startsWith("file://")) {
    // 处理file://协议：去除前缀
    path = path.slice("file://".length);
  }

  // 去除前导./和/
  path = path.replace(/^\.?\//, "").replace(/^\/+/, "");
  // 如果路径以包名开头，去除包名前缀
  if (packageName && path.toLowerCase().startsWith(`${packageName.toLowerCase()}/`)) {
    path = path.slice(packageName.length + 1);
  }
  return decodeURIComponentSafe(path); // 安全URL解码
}

// encodePath - 对URL路径的各段进行编码（保留/分隔符）
function encodePath(path) {
  return path.split("/").map((part) => encodeURIComponent(part)).join("/");
}

// appendCacheKey - 在URL后追加缓存键查询参数
function appendCacheKey(url, cacheKey) {
  if (!cacheKey) {
    return url; // 无缓存键时返回原URL
  }
  return `${url}${url.includes("?") ? "&" : "?"}_v=${encodeURIComponent(cacheKey)}`; // 追加_v=cacheKey
}