@echo off
setlocal
pushd "%~dp0"

if not defined VIDEO_RTSP_TRANSPORT set VIDEO_RTSP_TRANSPORT=prefer_tcp
if not defined VIDEO_STREAM_CHUNK_SIZE set VIDEO_STREAM_CHUNK_SIZE=65536
if not defined VIDEO_MJPEG_QUALITY set VIDEO_MJPEG_QUALITY=7
if not defined VIDEO_HWACCEL set VIDEO_HWACCEL=none
if not defined ROBOT_COMMAND_HOST set ROBOT_COMMAND_HOST=auto
if not defined ROBOT_COMMAND_PORT set ROBOT_COMMAND_PORT=14550
if not defined ROBOT_FEEDBACK_BIND_HOST set ROBOT_FEEDBACK_BIND_HOST=0.0.0.0
if not defined ROBOT_FEEDBACK_PORT set ROBOT_FEEDBACK_PORT=14551
if not defined ROBOT_DISCOVERY_PORT set ROBOT_DISCOVERY_PORT=14552
if not exist "%~dp0logs" mkdir "%~dp0logs"

where py >nul 2>nul
if %ERRORLEVEL%==0 (
  start "" py -3 "%~dp0ui_server.py" > "%~dp0logs\ui_server.log" 2>&1
  start "udp_gateway" py -3 "%~dp0udp_gateway.py"
  start "video_gateway" py -3 "%~dp0video_gateway.py"
) else (
  start "" /b python "%~dp0ui_server.py" > "%~dp0logs\ui_server.log" 2>&1
  start "udp_gateway" python "%~dp0udp_gateway.py"
  start "video_gateway" python "%~dp0video_gateway.py"
)

timeout /t 1 >nul
start "ManipulatorUI" "http://127.0.0.1:4173/"

popd
endlocal
