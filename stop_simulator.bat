@echo off
title Stop DroneRC Simulator
echo Stopping DroneRC Virtual ESP32 Simulator...
powershell -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*virtual_esp32_sim.py*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
echo Done.
pause
