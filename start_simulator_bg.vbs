Set WshShell = CreateObject("WScript.Shell")
WshShell.CurrentDirectory = "c:\Users\HP\OneDrive\Desktop\android_app"
WshShell.Run """C:\Users\HP\AppData\Local\Programs\Python\Python313\python.exe"" ""c:\Users\HP\OneDrive\Desktop\android_app\virtual_esp32_sim.py""", 0, False

