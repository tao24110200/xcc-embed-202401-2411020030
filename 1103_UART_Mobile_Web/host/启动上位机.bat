@echo off
chcp 65001 >nul
cd /d "%~dp0"

rem 本机 CMD 里的 python 是商店占位程序，必须用下面这个真实解释器
set "PY=C:\Users\hw\.workbuddy\binaries\python\versions\3.13.12\python.exe"
if not exist "%PY%" set "PY=python"

rem 串口号：可把 COM3 改成实际端口，或运行时传参，例如 启动上位机.bat COM5
set "COMPORT=COM3"
if not "%~1"=="" set "COMPORT=%~1"

echo ============================================================
echo   STM32 温湿度网关  串口=%COMPORT%  波特率=115200
echo   电脑网页: http://127.0.0.1:8765/
echo   手机网页: http://本机局域网IP:8765/  (ipconfig 查 WLAN 的 IPv4)
echo   前提: Keil 已下载程序、已退出调试并复位运行；串口助手已关闭
echo   停止服务: 在本窗口按 Ctrl+C
echo ============================================================

"%PY%" -c "import serial" >nul 2>&1
if errorlevel 1 (
  echo 首次运行，正在安装 pyserial...
  "%PY%" -m pip install -r requirements.txt
)

"%PY%" server.py --port %COMPORT% --http 8765
pause
