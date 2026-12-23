"""RTSP → MJPEG 低延迟转码模块

原 `video_gateway.py` 是一个独立 HTTP 服务（8082 端口），与页面服务分开监听。
现在页面服务与视频服务合并到 `ui_server.py` 的同一个端口（默认 4173），本模块
只保留 ffmpeg 拉流与 MJPEG 分块输出的实现，由 `ui_server` 的路由调用：

    GET /api/stream?url=<rtsp>   → JSON，返回实际播放地址
    GET /mjpeg?url=<rtsp>        → multipart/x-mixed-replace 图像流
    GET /health                  → ffmpeg 与低延迟参数状态

这样浏览器只需要访问一个端口，也不再有跨端口 CORS 问题。
"""

import os
import shutil
import socket
import subprocess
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
# RTSP 传输方式（udp 延迟最低，网络丢包严重时可改为 tcp）
RTSP_TRANSPORT = os.environ.get("VIDEO_RTSP_TRANSPORT", "udp")
# MJPEG 质量（2 最好最大，31 最差最小）
MJPEG_QUALITY = os.environ.get("VIDEO_MJPEG_QUALITY", "7")
# 单次向浏览器写出的字节数
CHUNK_SIZE = int(os.environ.get("VIDEO_STREAM_CHUNK_SIZE", "4096"))


def health():
    """返回视频网关自身的状态，供 /health 与排障使用"""
    return {
        "ok": True,
        "ffmpeg": bool(FFMPEG),
        "ffmpegPath": FFMPEG,
        "rtsp_transport": RTSP_TRANSPORT,
        "mjpeg_quality": MJPEG_QUALITY,
        "chunk_size": CHUNK_SIZE,
    }


def is_rtsp(url):
    """只代理 rtsp:// 地址，避免被当成任意 URL 的转发器"""
    return url.lower().startswith("rtsp://")


def stream_path(url):
    """返回播放地址（相对路径，跟随页面同源，不再写死端口）"""
    return f"/mjpeg?url={quote(url, safe='')}"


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

    cmd = [
        FFMPEG,
        "-hide_banner",
        "-loglevel",
        "warning",
        "-fflags",
        "nobuffer+discardcorrupt",
        "-flags",
        "low_delay",
        "-avioflags",
        "direct",
        "-probesize",
        "32",
        "-analyzeduration",
        "0",
        "-rtsp_transport",
        RTSP_TRANSPORT,
        "-max_delay",
        "0",
        "-reorder_queue_size",
        "0",
        "-use_wallclock_as_timestamps",
        "1",
        "-i",
        url,
        "-an",
        "-c:v",
        "mjpeg",
        "-q:v",
        MJPEG_QUALITY,
        "-fflags",
        "flush_packets",
        "-flush_packets",
        "1",
        "-f",
        "mpjpeg",
        "-boundary_tag",
        BOUNDARY,
        "pipe:1",
    ]

    handler.send_response(200)
    handler.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
    handler.send_header("Pragma", "no-cache")
    handler.send_header("Connection", "close")
    handler.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
    handler.end_headers()
    # MJPEG 是无限长的响应体，必须用关闭连接来界定结尾
    handler.close_connection = True

    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    try:
        while True:
            chunk = proc.stdout.read(CHUNK_SIZE)
            if not chunk:
                break
            handler.wfile.write(chunk)
            handler.wfile.flush()
    except (BrokenPipeError, ConnectionResetError, OSError):
        # 浏览器关闭预览、切换地址时的正常断流
        pass
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill()


if __name__ == "__main__":
    # 独立端口已取消：视频路由由 ui_server.py 提供
    print("视频路由已并入 ui_server.py，请运行: python ui_server.py")
    print(f"页面地址 http://127.0.0.1:{os.environ.get('UI_SERVER_PORT', '4173')}/  流地址 /api/stream?url=<rtsp>")