@echo off
chcp 65001 >nul
title 放行 TCP 8765（需要管理员权限）

netsh advfirewall firewall delete rule name="EnvTelemetry 8765" >nul 2>&1
netsh advfirewall firewall add rule name="EnvTelemetry 8765" dir=in action=allow protocol=TCP localport=8765
echo.
if errorlevel 1 (
  echo [失败] 权限不足。请右键本文件 -^> 以管理员身份运行
) else (
  echo [完成] 已放行 TCP 8765 入站
  echo 手机访问: http://[本机WLAN的IPv4]:8765/  (cmd 执行 ipconfig 查 WLAN IPv4，IP 会随网络变化)
)
echo.
pause
