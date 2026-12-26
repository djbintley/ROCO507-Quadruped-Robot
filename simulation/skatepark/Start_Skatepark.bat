@echo off
cd /d "%~dp0"
set "VENV_PY=%USERPROFILE%\.venvs\mujoco-studio\Scripts\python.exe"
if exist "%VENV_PY%" (
    "%VENV_PY%" "%~dp0run_skatepark.py" %*
) else (
    where py >nul 2>&1
    if not errorlevel 1 (
        py -3 "%~dp0run_skatepark.py" %*
    ) else (
        python "%~dp0run_skatepark.py" %*
    )
)
if errorlevel 1 pause
