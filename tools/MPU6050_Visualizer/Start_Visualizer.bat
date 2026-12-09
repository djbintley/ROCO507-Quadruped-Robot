@echo off
cd /d "%~dp0"
set "PYTHON_EXE=%LOCALAPPDATA%\Programs\Python\Python313\python.exe"
if exist "%PYTHON_EXE%" (
    "%PYTHON_EXE%" "%~dp0run_visualizer.py"
) else (
    py -3 "%~dp0run_visualizer.py"
)
if errorlevel 1 pause
