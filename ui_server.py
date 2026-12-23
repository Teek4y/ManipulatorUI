"""页面服务（静态资源 + 轨迹文件接口 + RTSP/MJPEG 视频路由）

原先分成两个 HTTP 服务：
    4173  页面静态资源 + /api/trajectory
    8082  /api/stream、/mjpeg、/health（RTSP 转 MJPEG）
两者同在本机、同为 HTTP、互不冲突，因此合并成一个端口，浏览器只访问 4173：

    GET  /                        页面
    GET  /trajectory/             轨迹目录列表（前端据此列出 .txt）
    GET  /api/stream?url=<rtsp>   返回 JSON 播放地址
    GET  /mjpeg?url=<rtsp>        MJPEG 图像流
    GET  /health                  服务状态（含 ffmpeg、UDP 网关无关）
    POST /api/trajectory          录制轨迹落盘
"""

import json
import os
import re
import tempfile
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import video_gateway


BASE_DIR = Path(__file__).resolve().parent
TRAJECTORY_DIR = BASE_DIR / "trajectory"
HOST = os.environ.get("UI_SERVER_HOST", "127.0.0.1")
PORT = int(os.environ.get("UI_SERVER_PORT", "4173"))
MAX_BODY_SIZE = 5 * 1024 * 1024
VALID_FILE_NAME = re.compile(r"^[^<>:\"/\\|?*\x00-\x1f]{1,80}$")
ALLOWED_ARMS = {"5", "7"}
ALLOWED_TRAJECTORY_EXTS = (".txt", ".csv")


def normalize_arm(value):
    arm = str(value or "").strip()
    return arm if arm in ALLOWED_ARMS else "7"


def trajectory_dir_for_arm(arm):
    normalized = normalize_arm(arm)
    target_dir = TRAJECTORY_DIR / f"arm{normalized}"
    target_dir.mkdir(parents=True, exist_ok=True)
    return target_dir


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(BASE_DIR), **kwargs)

    def end_headers(self):
        path = self.path.split("?", 1)[0].lower()
        if path.endswith(("/", ".html", ".js", ".css", ".json")) or path.startswith("/api/") or path == "/health":
            self.send_header("Cache-Control", "no-store")
        super().end_headers()

    # ── GET：视频路由优先，其余交给静态文件服务 ──
    def do_GET(self):
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)

        if parsed.path == "/health":
            payload = {"ok": True, "uiPort": PORT, "video": video_gateway.health()}
            self.write_json(payload)
            return

        if parsed.path == "/api/stream":
            url = (query.get("url") or [""])[0].strip()
            if not video_gateway.is_rtsp(url):
                self.write_json({"ok": False, "error": "Only rtsp:// URLs are accepted"}, 400)
                return
            self.write_json({
                "ok": True,
                "type": "mjpeg",
                "url": video_gateway.stream_path(url),
            })
            return

        if parsed.path == "/api/trajectories":
            arm = normalize_arm((query.get("arm") or ["7"])[0])
            target_dir = trajectory_dir_for_arm(arm)
            files = sorted(
                (
                    entry.name
                    for entry in target_dir.iterdir()
                    if entry.is_file()
                    and not entry.name.startswith(".")
                    and entry.name.lower().endswith(ALLOWED_TRAJECTORY_EXTS)
                ),
                key=str.lower,
            )
            self.write_json({
                "ok": True,
                "arm": arm,
                "folder": f"trajectory/arm{arm}",
                "files": files,
            })
            return

        if parsed.path == "/mjpeg":
            url = (query.get("url") or [""])[0].strip()
            video_gateway.stream_mjpeg(self, url)
            return

        # 页面、src/*.js、urdf、trajectory 目录列表等全部走静态服务
        super().do_GET()

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_POST(self):
        if self.path.split("?", 1)[0] != "/api/trajectory":
            self.write_json({"ok": False, "error": "接口不存在"}, 404)
            return

        try:
            size = int(self.headers.get("Content-Length") or "0")
        except ValueError:
            self.write_json({"ok": False, "error": "请求长度无效"}, 400)
            return
        if size <= 0 or size > MAX_BODY_SIZE:
            self.write_json({"ok": False, "error": "轨迹文件为空或超过 5 MB"}, 413)
            return

        try:
            payload = json.loads(self.rfile.read(size).decode("utf-8"))
            arm = normalize_arm(payload.get("arm") or payload.get("robotType"))
            file_name = self.normalize_file_name(payload.get("fileName"))
            text = payload.get("text")
            if not isinstance(text, str) or len(text.encode("utf-8")) > MAX_BODY_SIZE:
                raise ValueError("轨迹内容无效或超过 5 MB")
            lines = [line.strip() for line in text.splitlines() if line.strip()]
            if len(lines) < 2:
                raise ValueError("轨迹至少需要表头和起始姿态")
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as error:
            self.write_json({"ok": False, "error": str(error)}, 400)
            return

        target_dir = trajectory_dir_for_arm(arm)
        target = target_dir / file_name
        if target.exists():
            self.write_json({"ok": False, "error": f"文件 {file_name} 已存在，请更换文件名"}, 409)
            return

        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", newline="\n", delete=False,
                dir=target_dir, suffix=".tmp"
            ) as temp_file:
                temp_file.write(text)
                temp_path = Path(temp_file.name)
            os.replace(temp_path, target)
        except OSError as error:
            if temp_path and temp_path.exists():
                temp_path.unlink(missing_ok=True)
            self.write_json({"ok": False, "error": f"写入轨迹文件失败: {error}"}, 500)
            return

        self.write_json({
            "ok": True,
            "fileName": file_name,
            "arm": arm,
            "folder": f"trajectory/arm{arm}",
        }, 201)

    @staticmethod
    def normalize_file_name(value):
        name = str(value or "").strip()
        if not name.lower().endswith(ALLOWED_TRAJECTORY_EXTS):
            name += ".txt"
        if name in {".", ".."} or not VALID_FILE_NAME.fullmatch(name):
            raise ValueError("文件名包含无效字符")
        return name

    def write_json(self, payload, status=200):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main():
    for arm in ALLOWED_ARMS:
        trajectory_dir_for_arm(arm)
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"Manipulator UI listening on http://{HOST}:{PORT}")
    print(f"  page      http://{HOST}:{PORT}/")
    print(f"  video     http://{HOST}:{PORT}/api/stream?url=<rtsp>")
    if not video_gateway.FFMPEG:
        print("WARNING: ffmpeg not found. Install ffmpeg or set FFMPEG_PATH.")
    server.serve_forever()


if __name__ == "__main__":
    main()