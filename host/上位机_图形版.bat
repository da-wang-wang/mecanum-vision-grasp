@echo off
chcp 936 >nul
title 小车上位机 - 图形版
cd /d "%~dp0"

if not exist "上位机_图形版.ps1" goto NOFILE

echo 正在启动图形化上位机，请稍候...
echo 启动后这个黑窗口会自动最小化，可以不用管它。
echo.

powershell -NoProfile -STA -ExecutionPolicy Bypass -WindowStyle Minimized -File "上位机_图形版.ps1" %*

if errorlevel 1 goto FAILED
goto :EOF

:NOFILE
echo.
echo [错误] 找不到 "上位机_图形版.ps1"
echo        请把 .bat 和 .ps1 两个文件放在同一个文件夹里，再双击 .bat。
echo.
pause
goto :EOF

:FAILED
echo.
echo [错误] 上位机异常退出。
echo        详情请看同目录下的 "上位机_错误.log" 文件。
echo        常见原因：PowerShell 执行策略被限制，或 .NET 组件缺失。
echo.
pause
goto :EOF
