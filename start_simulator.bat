@echo off
title DroneRC Virtual ESP32 Simulator
cd /d "c:\Users\HP\OneDrive\Desktop\android_app"
echo Starting DroneRC Virtual ESP32 Simulator...
echo Local PC URL: http://127.0.0.1:8088/
echo For other phones/devices on same Wi-Fi/tether, use your PC IPv4:
ipconfig | findstr /i "IPv4"
echo.
"C:\Users\HP\AppData\Local\Programs\Python\Python313\python.exe" "c:\Users\HP\OneDrive\Desktop\android_app\virtual_esp32_sim.py"
pause
