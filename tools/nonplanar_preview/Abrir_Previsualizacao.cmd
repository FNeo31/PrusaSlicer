@echo off
cd /d "%~dp0"
where pyw.exe >nul 2>nul && (start "" pyw.exe -3 preview_gui.py & exit /b)
where pythonw.exe >nul 2>nul && (start "" pythonw.exe preview_gui.py & exit /b)
echo Este prototipo precisa de Python 3 para Windows com Tkinter.
pause
