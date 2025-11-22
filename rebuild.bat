@echo off
echo ========================================
echo ESP32 WebSocket项目重新编译脚本
echo ========================================
echo.

echo 正在清理旧的编译文件...
if exist build rmdir /s /q build
if exist sdkconfig del /f /q sdkconfig

echo.
echo 设置目标芯片为ESP32-S3...
call idf.py set-target esp32s3

echo.
echo 开始编译...
call idf.py build

echo.
echo ========================================
echo 编译完成！
echo ========================================
pause
