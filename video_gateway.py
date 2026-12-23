"""RTSP → MJPEG 低延迟转码模块

原 `video_gateway.py` 是一个独立 HTTP 服务（8082 端口），与页面服务分开监听。
现在页面服务与视频服务合并到 `ui_server.py` 的同一个端口（默认 4173），本模块
只保留 ffmpeg 拉流与 MJPEG 单槽最新帧中继的实现，由 `ui_server` 的路由调用：

    GET /api/stream?url=<rtsp>   → JSON，返回实际播放地址
    GET /mjpeg?url=<rtsp>        → multipart/x-mixed-replace 图像流
    GET /health                  → ffmpeg 与低延迟参数状态

这样浏览器只需要访问一个端口，也不再有跨端口 CORS 问题。
"""

import collections
import os
import shutil
import socket
import subprocess
import threading
import time
from urllib.parse import quote

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# ffmpeg 可执行文件：环境变量 > 项目目录下的 ffmpeg.exe > PATH
FFMPEG = (
    os.environ.get("FFMPEG_PATH")
    or (os.path.join(BASE_DIR, "ffmpeg.exe") if os.path.exists(os.path.join(BASE_DIR, "ffmpeg.exe")) else None)
    or shutil.which("ffmpeg")
)
# multipart 分块边界，前端不需要关心
BOUNDARY = "ffmpeg"
# RTSP 传输方式：prefer_tcp（默认，优先 TCP 防丢包花屏/损坏 SEI，失败自动回退 UDP）、tcp、udp 等
RTSP_TRANSPORT = os.environ.get("VIDEO_RTSP_TRANSPORT", "prefer_tcp").strip().lower()
# MJPEG 质量（2 最好最大，31 最差最小）
MJPEG_QUALITY = os.environ.get("VIDEO_MJPEG_QUALITY", "7")
# stdout 单次无缓冲读取块上限（bufsize=0 下有数据即返回，避免小缓冲凑满阻塞帧尾）
CHUNK_SIZE = max(4096, int(os.environ.get("VIDEO_STREAM_CHUNK_SIZE", "65536")))
# 适度的探测窗口：确保完整解析 SPS/PPS，稳态解码后不增加额外时延
PROBESIZE = os.environ.get("VIDEO_PROBESIZE", "65536")
ANALYZEDURATION = os.environ.get("VIDEO_ANALYZEDURATION", "300000")
# RTSP socket I/O 超时（微秒，默认 5s），避免断网时 ffmpeg 永久挂死
RTSP_TIMEOUT_US = os.environ.get("VIDEO_RTSP_TIMEOUT_US", "5000000")
# RTSP 底层接收缓冲区（字节，默认 2MB），缓解突发 I 帧与微抖动丢包
RTSP_BUFFER_SIZE = os.environ.get("VIDEO_RTSP_BUFFER_SIZE", "2097152")
# RTP 乱序重排队列包数与解复用最大时延（微秒，默认 50ms），兼容 UDP 回退场景
REORDER_QUEUE_SIZE = os.environ.get("VIDEO_REORDER_QUEUE_SIZE", "32")
MAX_DELAY_US = os.environ.get("VIDEO_MAX_DELAY_US", "50000")
# 硬件解码（默认 none：实测 RTSP→MJPEG 在无 CUDA MJPEG 编码器时 CPU slice 解码更快）
# 可选：none / cuda / d3d11va / d3d12va / auto（首帧前失败会自动回退 CPU）
HWACCEL = os.environ.get("VIDEO_HWACCEL", "none").strip().lower()
# 首帧等待超时（秒）
FIRST_FRAME_TIMEOUT_SEC = float(os.environ.get("VIDEO_FIRST_FRAME_TIMEOUT_SEC", "8.0"))

_EXPLICIT_TRANSPORTS = {"tcp", "udp", "udp_multicast", "http", "https"}
_DISABLED_HWACCELS = {"", "none", "off", "cpu"}


def _normalize_hwaccel(hwaccel):
    value = (HWACCEL if hwaccel is None else str(hwaccel)).strip().lower()
    if value in _DISABLED_HWACCELS:
        return None
    return value


def health():
    """返回视频网关自身的状态，供 /health 与排障使用"""
    return {
        "ok": True,
        "ffmpeg": bool(FFMPEG),
        "ffmpegPath": FFMPEG,
        "rtsp_transport": RTSP_TRANSPORT,
        "hwaccel": _normalize_hwaccel(HWACCEL) or "none",
        "probesize": PROBESIZE,
        "analyzeduration": ANALYZEDURATION,
        "rtsp_timeout_us": RTSP_TIMEOUT_US,
        "mjpeg_quality": MJPEG_QUALITY,
        "chunk_size": CHUNK_SIZE,
    }


def is_rtsp(url):
    """只代理 rtsp:// 地址，避免被当成任意 URL 的转发器"""
    return url.lower().startswith("rtsp://")


def stream_path(url):
    """返回播放地址（相对路径，跟随页面同源，不再写死端口）"""
    return f"/mjpeg?url={quote(url, safe='')}"


def build_ffmpeg_cmd(url, hwaccel=None):
    """构造低延迟、抗丢包、禁止自动旋转的 ffmpeg RTSP→MJPEG 命令。"""
    effective_hwaccel = _normalize_hwaccel(hwaccel)
    cmd = [
        FFMPEG,
        "-hide_banner",
        "-loglevel",
        "warning",
        "-fflags",
        "nobuffer+discardcorrupt",
        "-flags",
        "low_delay",
        "-noautorotate",
        "-probesize",
        str(PROBESIZE),
        "-analyzeduration",
        str(ANALYZEDURATION),
        "-allowed_media_types",
        "video",
        "-timeout",
        str(RTSP_TIMEOUT_US),
        "-buffer_size",
        str(RTSP_BUFFER_SIZE),
        "-max_delay",
        str(MAX_DELAY_US),
        "-reorder_queue_size",
        str(REORDER_QUEUE_SIZE),
    ]
    if RTSP_TRANSPORT in _EXPLICIT_TRANSPORTS:
        cmd.extend(["-rtsp_transport", RTSP_TRANSPORT])
    else:
        cmd.extend(["-rtsp_flags", "prefer_tcp"])
    cmd.extend(["-use_wallclock_as_timestamps", "1"])
    if effective_hwaccel:
        cmd.extend(["-hwaccel", effective_hwaccel])
    else:
        # 切片线程避免默认帧级多线程引入多帧流水线缓冲延迟
        cmd.extend(["-thread_type", "slice"])
    cmd.extend([
        "-i",
        url,
        "-an",
        "-sn",
        "-dn",
        # 丢弃任何 DISPLAYMATRIX 帧侧数据，彻底阻止码流损坏引起的随机角度旋转
        "-vf",
        "sidedata=mode=delete:type=DISPLAYMATRIX",
        "-c:v",
        "mjpeg",
        # 兼容摄像头标准的 TV-range yuv420p 输出，避免 FFmpeg 8.x 报 -22
        "-strict",
        "unofficial",
        "-thread_type",
        "slice",
        # 默认霍夫曼表减少一次扫描，降低单帧 JPEG 编码开销
        "-huffman",
        "default",
        "-q:v",
        str(MJPEG_QUALITY),
        "-fflags",
        "flush_packets",
        "-flush_packets",
        "1",
        "-f",
        "mpjpeg",
        "-boundary_tag",
        BOUNDARY,
        "pipe:1",
    ])
    return cmd


class _MpjpegRelay:
    """无缓冲读取 ffmpeg mpjpeg 输出并维护单槽最新完整 JPEG 帧（慢客户端自动丢旧帧）。"""

    def __init__(self, cmd):
        self._cmd = cmd
        self._marker = f"--{BOUNDARY}".encode("ascii")
        self._proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )
        self._cond = threading.Condition()
        self._latest_frame = None
        self._frame_seq = 0
        self._dropped = 0
        self._eof = False
        self._closed = False
        self._stderr_lines = collections.deque(maxlen=8)
        self._stderr_lock = threading.Lock()

        self._stderr_thread = threading.Thread(target=self._stderr_loop, daemon=True)
        self._stdout_thread = threading.Thread(target=self._stdout_loop, daemon=True)
        self._stderr_thread.start()
        self._stdout_thread.start()

    @property
    def eof(self):
        with self._cond:
            return self._eof

    @property
    def dropped(self):
        with self._cond:
            return self._dropped

    def _stderr_loop(self):
        try:
            for raw_line in iter(self._proc.stderr.readline, b""):
                line = raw_line.decode("utf-8", errors="replace").strip()
                if line:
                    with self._stderr_lock:
                        self._stderr_lines.append(line)
        except (OSError, ValueError):
            pass

    def _publish_frame(self, frame):
        with self._cond:
            if self._latest_frame is not None and not self._consumed:
                self._dropped += 1
            self._latest_frame = frame
            self._frame_seq += 1
            self._consumed = False
            self._cond.notify_all()

    def _stdout_loop(self):
        self._consumed = True
        buf = bytearray()
        marker = self._marker
        try:
            while not self._closed:
                chunk = self._proc.stdout.read(CHUNK_SIZE)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    b_idx = buf.find(marker)
                    if b_idx == -1:
                        keep = len(marker) + 16
                        if len(buf) > keep:
                            del buf[:-keep]
                        break
                    if b_idx > 0:
                        del buf[:b_idx]

                    hdr_end = buf.find(b"\r\n\r\n")
                    if hdr_end == -1:
                        break

                    header_bytes = bytes(buf[:hdr_end])
                    content_len = _parse_content_length(header_bytes)
                    payload_start = hdr_end + 4

                    if content_len is not None and content_len > 0:
                        if len(buf) < payload_start + content_len:
                            break
                        frame = bytes(buf[payload_start:payload_start + content_len])
                        del buf[:payload_start + content_len]
                        if frame.startswith(b"\xff\xd8"):
                            self._publish_frame(frame)
                        continue

                    # 兜底：若缺少 Content-Length，按 JPEG SOI/EOI 截取完整帧
                    soi = buf.find(b"\xff\xd8", payload_start)
                    if soi == -1:
                        next_b = buf.find(marker, payload_start)
                        if next_b != -1:
                            del buf[:next_b]
                            continue
                        break
                    eoi = buf.find(b"\xff\xd9", soi + 2)
                    if eoi == -1:
                        next_b = buf.find(marker, payload_start)
                        if next_b != -1:
                            del buf[:next_b]
                            continue
                        break
                    frame = bytes(buf[soi:eoi + 2])
                    del buf[:eoi + 2]
                    self._publish_frame(frame)
        except (OSError, ValueError):
            pass
        finally:
            with self._cond:
                self._eof = True
                self._cond.notify_all()

    def wait_frame(self, last_seq, timeout=1.0):
        """等待新于 last_seq 的最新完整 JPEG 帧；EOF 或超时返回 (None, last_seq)。"""
        deadline = time.monotonic() + max(0.0, timeout)
        with self._cond:
            while self._frame_seq <= last_seq and not self._eof and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, last_seq
                self._cond.wait(timeout=remaining)
            if self._frame_seq > last_seq and self._latest_frame is not None:
                self._consumed = True
                return self._latest_frame, self._frame_seq
            return None, last_seq

    def last_errors(self):
        with self._stderr_lock:
            return " | ".join(self._stderr_lines)

    def close(self):
        self._closed = True
        with self._cond:
            self._eof = True
            self._cond.notify_all()
        proc = self._proc
        if proc is None:
            return
        try:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    try:
                        proc.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        pass
        except OSError:
            pass
        for pipe in (proc.stdout, proc.stderr):
            if pipe is not None:
                try:
                    pipe.close()
                except OSError:
                    pass


def _parse_content_length(header_bytes):
    for raw_line in header_bytes.split(b"\r\n"):
        lower = raw_line.lower()
        if lower.startswith(b"content-length:"):
            try:
                return int(raw_line.split(b":", 1)[1].strip())
            except ValueError:
                return None
    return None


def _write_multipart_frame(handler, frame):
    header = (
        f"--{BOUNDARY}\r\n"
        "Content-Type: image/jpeg\r\n"
        f"Content-Length: {len(frame)}\r\n"
        "\r\n"
    ).encode("ascii")
    handler.wfile.write(header)
    handler.wfile.write(frame)
    handler.wfile.write(b"\r\n")
    handler.wfile.flush()


def stream_mjpeg(handler, url):
    """把 RTSP 流以 MJPEG 形式写进给定的 HTTP handler

    Args:
        handler: 已建立连接的 HTTP 请求处理器（需有 send_response/wfile 等）
        url: rtsp:// 源地址
    """
    if not is_rtsp(url):
        handler.send_error(400, "Only rtsp:// URLs are accepted")
        return
    if not FFMPEG:
        handler.send_error(500, "ffmpeg was not found. Add it to PATH or set FFMPEG_PATH.")
        return

    try:
        # 低延迟：关闭 Nagle，避免小分块被合并
        handler.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        pass

    requested_hwaccel = _normalize_hwaccel(HWACCEL)
    relay = _MpjpegRelay(build_ffmpeg_cmd(url, hwaccel=requested_hwaccel))
    frame, last_seq = relay.wait_frame(0, timeout=FIRST_FRAME_TIMEOUT_SEC)

    # 若启用了硬件解码但在首帧前失败，自动回退到 CPU 切片解码
    if frame is None and requested_hwaccel and relay.eof:
        err_detail = relay.last_errors()
        print(
            f"[video_gateway] hwaccel={requested_hwaccel} failed before first frame "
            f"({err_detail or 'no stderr'}); falling back to CPU slice decoding"
        )
        relay.close()
        relay = _MpjpegRelay(build_ffmpeg_cmd(url, hwaccel="none"))
        frame, last_seq = relay.wait_frame(0, timeout=FIRST_FRAME_TIMEOUT_SEC)

    if frame is None:
        err_detail = relay.last_errors()
        print(
            f"[video_gateway] failed to open RTSP stream {url}: "
            f"{err_detail or 'timed out waiting for first frame'}"
        )
        relay.close()
        handler.send_error(502, "Unable to open RTSP video stream")
        return

    handler.send_response(200)
    handler.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
    handler.send_header("Pragma", "no-cache")
    handler.send_header("Connection", "close")
    handler.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
    handler.end_headers()
    # MJPEG 是无限长的响应体，必须用关闭连接来界定结尾
    handler.close_connection = True

    try:
        _write_multipart_frame(handler, frame)
        while True:
            next_frame, next_seq = relay.wait_frame(last_seq, timeout=1.0)
            if next_frame is None:
                if relay.eof:
                    break
                continue
            last_seq = next_seq
            _write_multipart_frame(handler, next_frame)
    except (BrokenPipeError, ConnectionResetError, OSError):
        # 浏览器关闭预览、切换地址时的正常断流
        pass
    finally:
        relay.close()


if __name__ == "__main__":
    # 独立端口已取消：视频路由由 ui_server.py 提供
    print("视频路由已并入 ui_server.py，请运行: python ui_server.py")
    print(f"页面地址 http://127.0.0.1:{os.environ.get('UI_SERVER_PORT', '4173')}/  流地址 /api/stream?url=<rtsp>")
