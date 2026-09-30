@echo off
setlocal
cd /d "%~dp0"
set "ROBOT_PYTHON=%LOCALAPPDATA%\Python\pythoncore-3.14-64\python.exe"
if not exist "%ROBOT_PYTHON%" (
    echo Python was not found at "%ROBOT_PYTHON%".
    echo Update ROBOT_PYTHON in this batch file to your Python executable.
    pause
    exit /b 1
)
"%ROBOT_PYTHON%" -X utf8 "%~dp0denso_robot_ui\main.py"
if errorlevel 1 (
    echo.
    echo The GUI exited with an error. See the message above.
    pause
    exit /b 1
)
endlocal
