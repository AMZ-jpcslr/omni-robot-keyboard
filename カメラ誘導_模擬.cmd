@echo off
cd /d "%~dp0"
if not exist "camera_nav\models\yolox_tiny.onnx" (
  powershell -NoProfile -ExecutionPolicy Bypass -File setup_camera_nav.ps1
  if errorlevel 1 (pause & exit /b 1)
)
.venv\Scripts\python.exe -m camera_nav --simulate %*
if errorlevel 1 pause
