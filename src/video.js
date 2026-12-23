/**
 * 视频预览模块
 *
 * 提供 VideoPreview 类，支持多种视频源的实时预览：
 * - USB 本地相机（getUserMedia API）
 * - RTSP 流（通过网关代理转为 MJPEG/浏览器可播放格式）
 * - MJPEG 流（img 标签持续加载）
 * - 浏览器原生视频源（MP4/WebSocket 等）
 *
 * 还支持画面旋转、代理 URL 模板替换、缓存破坏等辅助功能。
 */

// ─── VideoPreview 类 ────────────────────────────────────────────────

/**
 * 视频预览控制器
 * 管理视频/图像元素的显示、多传输方式切换、画面旋转和状态提示
 */
export class VideoPreview {

  /**
   * 构造函数：初始化视频预览控制器
   * @param {Object} elements - DOM 元素集合 { video, image, stage, status }
   * @param {Object} config   - 全局配置对象（含 video.proxyTemplate / video.gatewayApi 等）
   */
  constructor(elements, config) {
    // 保存 <video> 元素引用，用于 USB 相机 / 浏览器原生视频源
    this.video = elements.video;
    // 保存 <img> 元素引用，用于 MJPEG 流显示
    this.image = elements.image;
    // 保存舞台容器元素，用于添加/移除 CSS 类（is-video / is-mjpeg）
    this.stage = elements.stage;
    // 保存状态提示元素，用于显示连接/错误/分辨率等信息
    this.status = elements.status;
    // 保存配置对象引用
    this.config = config;
    // 请求 ID 计数器，用于取消过期的异步请求（每次 open 递增）
    this.requestId = 0;
    // 本地 USB 相机流引用，关闭时需停止所有轨道
    this.localStream = null;
    // 当前画面旋转角度（0/90/180/270），默认 0
    this.rotation = 0;
    // 画面翻转状态：水平翻转 / 垂直翻转
    this.flipH = false;
    this.flipV = false;
    // RTSP MJPEG 断流自动重连定时器与重试计数
    this.reconnectTimer = null;
    this.reconnectAttempt = 0;
    // 创建 ResizeObserver 监听舞台容器尺寸变化，变化时重新应用旋转缩放
    this.resizeObserver = new ResizeObserver(() => this.applyRotation());
    // 开始观察舞台容器的尺寸
    this.resizeObserver.observe(this.stage);
    // 初始化时应用一次旋转（确保默认状态正确）
    this.applyRotation();
  }

  /**
   * 更新配置对象引用（配置热加载时调用）
   * @param {Object} config - 新的配置对象
   */
  setConfig(config) {
    this.config = config;
  }

  /**
   * 画面顺时针旋转 90°
   * 每次调用增加 90°，超过 360° 取模回到 0°
   */
  rotateClockwise() {
    // 旋转角度增加 90°，取模 360 保证在 0~359 范围内
    this.rotation = (this.rotation + 90) % 360;
    // 重新应用旋转 CSS 变换
    this.applyRotation();
    // 在状态栏显示当前旋转与翻转状态
    this.updateTransformStatus();
  }

  /**
   * 切换水平翻转
   * @returns {boolean} 切换后的水平翻转状态
   */
  toggleFlipHorizontal() {
    this.flipH = !this.flipH;
    this.applyRotation();
    this.updateTransformStatus();
    return this.flipH;
  }

  /**
   * 切换垂直翻转
   * @returns {boolean} 切换后的垂直翻转状态
   */
  toggleFlipVertical() {
    this.flipV = !this.flipV;
    this.applyRotation();
    this.updateTransformStatus();
    return this.flipV;
  }

  updateTransformStatus() {
    const parts = [`旋转 ${this.rotation}°`];
    if (this.flipH) {
      parts.push("水平翻转");
    }
    if (this.flipV) {
      parts.push("垂直翻转");
    }
    this.status.textContent = `画面状态: ${parts.join(" · ")}`;
  }

  /**
   * 打开视频源（主入口方法）
   * 根据传输方式和 URL 协议自动选择合适的打开策略
   * @param {string} rawUrl    - 原始视频地址（可能含前后空格）
   * @param {string} transport - 传输方式："usb" / "mjpeg" / "proxy" / 其他
   */
  async open(rawUrl, transport) {
    // 去除 URL 前后空格
    const url = rawUrl.trim();
    // 递增请求 ID，用于取消之前未完成的异步请求
    const requestId = ++this.requestId;
    // 清除当前视频/图像源和状态
    this.clear();

    // ── USB 相机模式 ──
    // 如果传输方式为 "usb"，走本地相机路径
    if (transport === "usb") {
      await this.openUsbCamera(requestId);
      return;
    }

    // ── 空地址检查 ──
    // 如果 URL 为空，仅显示等待提示
    if (!url) {
      this.status.textContent = "等待视频地址";
      return;
    }

    // ── RTSP 直连模式 ──
    // 如果 URL 以 rtsp:// 开头且传输方式不是 "proxy"，走 RTSP 网关路径
    if (/^rtsp:\/\//i.test(url) && transport !== "proxy") {
      await this.openRtspGateway(url, requestId);
      return;
    }

    // ── 代理/模板替换 ──
    // 根据 transport 和配置模板解析最终 URL
    const resolvedUrl = this.resolveUrl(url, transport);

    // ── MJPEG 模式 ──
    // 如果传输方式为 "mjpeg"，使用 <img> 标签加载 MJPEG 流
    if (transport === "mjpeg") {
      this.applyMjpegSource(resolvedUrl, "MJPEG预览已打开");
      return;
    }

    // ── 浏览器原生视频源 ──
    // 其他情况（包括代理后的 URL），使用 <video> 标签加载
    this.applyBrowserVideoSource(resolvedUrl);
  }

  clearReconnectTimer() {
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  /**
   * 清除当前视频/图像源，重置所有状态
   * 在切换视频源之前调用，确保干净的状态
   */
  clear() {
    // 取消待执行的自动重连
    this.clearReconnectTimer();
    this.reconnectAttempt = 0;
    // 停止本地 USB 相机流（如果有）
    this.stopLocalStream();
    // 暂停 <video> 播放
    this.video.pause();
    // 清除 srcObject（USB 相机流引用）
    this.video.srcObject = null;
    // 移除 src 属性（浏览器视频源引用）
    this.video.removeAttribute("src");
    // 清除 onloadedmetadata 回调
    this.video.onloadedmetadata = null;
    // 清除 onerror 回调
    this.video.onerror = null;
    // 触发 <video> 重新加载（释放之前的资源）
    this.video.load();
    // 清除 <img> 的 onload 回调
    this.image.onload = null;
    // 清除 <img> 的 onerror 回调
    this.image.onerror = null;
    // 移除 <img> 的 src 属性
    this.image.removeAttribute("src");
    // 移除舞台的 CSS 状态类
    this.stage.classList.remove("is-video", "is-mjpeg");
    // 重新应用旋转（重置后可能需要更新缩放）
    this.applyRotation();
  }

  /**
   * 打开本地 USB 相机
   * 使用 navigator.mediaDevices.getUserMedia 请求相机权限并获取视频流
   * @param {number} requestId - 当前请求 ID，用于过期检查
   */
  async openUsbCamera(requestId) {
    // 检查浏览器是否支持 getUserMedia API
    if (!navigator.mediaDevices?.getUserMedia) {
      this.status.textContent = "当前浏览器不支持USB相机访问";
      return;
    }

    // 提示用户正在请求相机权限
    this.status.textContent = "正在请求本地USB相机权限";
    try {
      // 请求相机视频流，指定理想分辨率和帧率
      const stream = await navigator.mediaDevices.getUserMedia({
        video: {
          // 理想宽度 1280px
          width: { ideal: 1280 },
          // 理想高度 720px
          height: { ideal: 720 },
          // 理想帧率 30fps
          frameRate: { ideal: 30 }
        },
        // 不需要音频
        audio: false
      });

      // ── 过期请求检查 ──
      // 如果在等待权限期间用户已切换到其他源，则停止此流
      if (requestId !== this.requestId) {
        // 停止流中的所有轨道，释放相机
        stream.getTracks().forEach((track) => track.stop());
        return;
      }

      // 保存流引用，以便后续关闭
      this.localStream = stream;
      // 将流赋给 <video> 的 srcObject
      this.video.srcObject = stream;
      // 静音播放（自动播放策略要求）
      this.video.muted = true;
      // 允许内联播放（iOS Safari 需要）
      this.video.playsInline = true;
      // 添加 CSS 类标记当前为视频模式
      this.stage.classList.add("is-video");

      // 元数据加载完成回调：获取实际分辨率并显示
      this.video.onloadedmetadata = () => {
        // 获取视频轨道的第一个轨道
        const track = stream.getVideoTracks()[0];
        // 获取轨道的实际设置（含分辨率、帧率等）
        const settings = track?.getSettings?.() || {};
        // 优先使用轨道设置中的分辨率，回退到 video 元素的分辨率
        const width = settings.width || this.video.videoWidth || 0;
        const height = settings.height || this.video.videoHeight || 0;
        // 如果获取到分辨率则显示，否则仅显示预览中
        this.status.textContent = width && height ? `USB相机预览中 ${width}x${height}` : "USB相机预览中";
      };

      // 开始播放视频流
      await this.video.play();
    } catch (error) {
      // 仅当请求未过期时才显示错误信息
      if (requestId === this.requestId) {
        this.status.textContent = `USB相机打开失败: ${cameraErrorMessage(error)}`;
      }
    }
  }

  /**
   * 通过 RTSP 网关打开 RTSP 视频流
   * 向网关 API 发送请求，网关将 RTSP 流转为浏览器可播放格式
   * @param {string} url       - RTSP 地址（如 rtsp://192.168.1.100:554/stream）
   * @param {number} requestId - 当前请求 ID，用于过期检查
   */
  async openRtspGateway(url, requestId) {
    // 根据配置模板解析网关 API 地址
    const gatewayUrl = this.resolveGatewayUrl(url);
    // 提示正在启动网关
    this.status.textContent = "正在启动RTSP视频网关";

    try {
      // 向网关 API 发送 GET 请求，禁用缓存
      const response = await fetch(gatewayUrl, { cache: "no-store" });
      // 检查 HTTP 状态码
      if (!response.ok) {
        throw new Error(`HTTP ${response.status}`);
      }
      // 解析网关返回的 JSON 响应
      const info = await response.json();

      // ── 过期请求检查 ──
      // 如果在等待网关响应期间用户已切换源，则忽略结果
      if (requestId !== this.requestId) {
        return;
      }

      // 检查网关返回的状态和视频地址
      if (!info.ok || !info.url) {
        throw new Error(info.error || "网关未返回视频地址");
      }

      // ── 根据网关返回的类型选择显示方式 ──
      // 如果网关返回 MJPEG 类型或 URL 中包含 /mjpeg，使用 <img> 标签
      if (info.type === "mjpeg" || /\/mjpeg(\?|$)/i.test(info.url)) {
        this.applyMjpegSource(info.url, "RTSP拉流中", { autoReconnect: true, requestId });
      } else {
        // 否则使用 <video> 标签（如 HLS/DASH/WebSocket 等）
        this.applyBrowserVideoSource(info.url);
      }
    } catch (error) {
      // 仅当请求未过期时才显示错误信息
      if (requestId === this.requestId) {
        this.status.textContent = `RTSP网关不可用: ${error.message}`;
      }
    }
  }

  /**
   * 应用浏览器原生视频源
   * 直接将 URL 赋给 <video> 的 src 属性，适用于 MP4/HLS/WebSocket 等格式
   * @param {string} url - 视频源 URL
   */
  applyBrowserVideoSource(url) {
    // 设置视频源地址
    this.video.src = url;
    // 静音播放（满足浏览器自动播放策略）
    this.video.muted = true;
    // 允许内联播放
    this.video.playsInline = true;
    // 添加 CSS 类标记当前为视频模式
    this.stage.classList.add("is-video");

    // 元数据加载完成回调：获取视频分辨率
    this.video.onloadedmetadata = () => {
      // 获取视频实际宽度
      const width = this.video.videoWidth || 0;
      // 获取视频实际高度
      const height = this.video.videoHeight || 0;
      // 显示分辨率信息或通用提示
      this.status.textContent = width && height ? `视频预览已打开 ${width}x${height}` : "视频预览已打开";
    };

    // 错误回调：视频加载失败
    this.video.onerror = () => {
      this.status.textContent = "视频加载失败，请检查代理或地址";
    };

    // 尝试自动播放
    this.video.play()
      .then(() => {
        // 播放成功但未获取到分辨率时，显示通用提示
        if (!this.video.videoWidth) {
          this.status.textContent = "视频预览已打开";
        }
      })
      .catch(() => {
        // 播放失败（可能因浏览器自动播放策略限制）
        this.status.textContent = "视频加载失败，请检查代理或地址";
      });
  }

  /**
   * 应用 MJPEG 视频源
   * 使用 <img> 标签加载 MJPEG 流（服务器持续推送 JPEG 帧）
   * @param {string} url     - MJPEG 流 URL
   * @param {string} message - 成功时显示的提示文本
   */
  applyMjpegSource(url, message, options = {}) {
    const autoReconnect = Boolean(options.autoReconnect);
    const requestId = options.requestId ?? this.requestId;
    this.clearReconnectTimer();
    // 在 URL 后追加缓存破坏参数，避免浏览器缓存 MJPEG 流
    const cacheBustedUrl = appendCacheBuster(url);

    // 图片加载完成回调：获取原始分辨率
    this.image.onload = () => {
      if (requestId !== this.requestId) {
        return;
      }
      this.reconnectAttempt = 0;
      // 获取图片原始宽度
      const width = this.image.naturalWidth || 0;
      // 获取图片原始高度
      const height = this.image.naturalHeight || 0;
      // 显示分辨率信息或通用提示
      this.status.textContent = width && height ? `${message} ${width}x${height}` : message;
    };

    // 图片加载失败回调
    this.image.onerror = () => {
      if (requestId !== this.requestId) {
        return;
      }
      if (!autoReconnect) {
        this.status.textContent = "MJPEG视频加载失败，请检查RTSP网关或地址";
        return;
      }
      this.reconnectAttempt += 1;
      const delay = Math.min(5000, 1500 + (this.reconnectAttempt - 1) * 1000);
      this.status.textContent = `RTSP视频流中断，${(delay / 1000).toFixed(1)}s后自动重连 (第${this.reconnectAttempt}次)`;
      this.clearReconnectTimer();
      this.reconnectTimer = window.setTimeout(() => {
        this.reconnectTimer = null;
        if (requestId !== this.requestId) {
          return;
        }
        this.applyMjpegSource(url, message, { autoReconnect: true, requestId });
      }, delay);
    };

    // 设置图片源，触发 MJPEG 流加载
    this.image.src = cacheBustedUrl;
    // 添加 CSS 类标记当前为 MJPEG 模式
    this.stage.classList.add("is-mjpeg");
    // 立即显示提示信息（onload 可能在稍后更新）
    this.status.textContent = message;
  }

  /**
   * 停止本地 USB 相机流
   * 释放相机设备，停止所有轨道
   */
  stopLocalStream() {
    // 如果没有活跃的本地流，直接返回
    if (!this.localStream) {
      return;
    }
    // 停止流中的所有轨道（视频轨道、音频轨道等）
    this.localStream.getTracks().forEach((track) => track.stop());
    // 清空流引用
    this.localStream = null;
  }

  /**
   * 应用画面旋转 CSS 变换
   * 当旋转 90°/270° 时需要额外缩放以适配容器宽高比互换
   */
  applyRotation() {
    // 如果旋转角度是 90° 或 270°（宽高互换），需要计算缩放比例
    const baseScale = this.rotation % 180 === 90 ? this.rotatedScale() : 1;
    const scaleX = baseScale * (this.flipH ? -1 : 1);
    const scaleY = baseScale * (this.flipV ? -1 : 1);
    // 构建 CSS transform：先旋转再缩放/翻转
    const transform = `rotate(${this.rotation}deg) scale(${scaleX}, ${scaleY})`;
    // 应用到 <video> 元素
    this.video.style.transform = transform;
    // 应用到 <img> 元素
    this.image.style.transform = transform;
  }

  /**
   * 计算旋转 90°/270° 时的缩放比例
   * 旋转后视频宽高互换，需要缩放以完整显示在容器内
   * @returns {number} 缩放比例
   */
  rotatedScale() {
    // 获取舞台容器的边界矩形
    const rect = this.stage.getBoundingClientRect();
    // 如果容器尺寸为 0（尚未渲染），返回 1（不缩放）
    if (!rect.width || !rect.height) {
      return 1;
    }
    // 取宽高比和其倒数的较小值，确保旋转后视频完全可见
    // 例如：容器 800x600，视频 1920x1080 旋转后变为 1080x1920
    // scale = min(800/600, 600/800) = min(1.33, 0.75) = 0.75
    return Math.min(rect.width / rect.height, rect.height / rect.width);
  }

  /**
   * 根据传输方式和配置模板解析最终视频 URL
   * 仅在 transport 为 "proxy" 时进行模板替换
   * @param {string} url       - 原始视频 URL
   * @param {string} transport - 传输方式
   * @returns {string} 解析后的 URL
   */
  resolveUrl(url, transport) {
    // 非 proxy 模式直接返回原始 URL
    if (transport !== "proxy") {
      return url;
    }
    // 从配置中获取代理 URL 模板，默认为 "{url}"（即不替换）
    const template = this.config?.video?.proxyTemplate || "{url}";
    // 替换 {url} 占位符为原始 URL
    // 替换 {encodedUrl} 占位符为 URL 编码后的原始 URL
    return template
      .replaceAll("{url}", url)
      .replaceAll("{encodedUrl}", encodeURIComponent(url));
  }

  /**
   * 解析 RTSP 网关 API 地址
   * 将 RTSP URL 嵌入网关 API 模板中
   * @param {string} url - RTSP 地址
   * @returns {string} 网关 API 完整 URL
   */
  resolveGatewayUrl(url) {
    // 从配置中获取视频路由模板，默认为同源页面服务的 /api/stream
    const template = this.config?.video?.gatewayApi || "/api/stream?url={encodedUrl}";
    // 替换 {url} 占位符为原始 RTSP 地址
    // 替换 {encodedUrl} 占位符为 URL 编码后的 RTSP 地址
    return template
      .replaceAll("{url}", url)
      .replaceAll("{encodedUrl}", encodeURIComponent(url));
  }
}

// ─── 模块级辅助函数 ────────────────────────────────────────────────

/**
 * 在 URL 后追加缓存破坏参数
 * 防止浏览器缓存 MJPEG 流或代理响应
 * @param {string} url - 原始 URL
 * @returns {string} 追加缓存参数后的 URL
 */
function appendCacheBuster(url) {
  // 如果 URL 已含查询参数用 & 连接，否则用 ? 开始查询字符串
  // _= 时间戳 确保每次请求 URL 不同，绕过缓存
  return `${url}${url.includes("?") ? "&" : "?"}_=${Date.now()}`;
}

/**
 * 将相机错误对象转换为中文错误消息
 * @param {Error} error - getUserMedia 抛出的错误对象
 * @returns {string} 中文错误描述
 */
function cameraErrorMessage(error) {
  // 用户拒绝了相机权限
  if (error?.name === "NotAllowedError") {
    return "权限被拒绝";
  }
  // 找不到相机设备
  if (error?.name === "NotFoundError") {
    return "未找到相机";
  }
  // 相机被其他应用占用
  if (error?.name === "NotReadableError") {
    return "相机被占用";
  }
  // 其他未知错误，返回原始错误消息或默认文本
  return error?.message || "未知错误";
}