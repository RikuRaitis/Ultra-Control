@echo off
setlocal
set "GUI_DIR=%~dp0"
cd /d "%GUI_DIR%"
rem Respect an optional explicit Python executable override.
if defined ROBOT_PYTHON goto validate_python

rem Resolve the real executable, including installations outside PATH.
for /f "delims=" %%P in ('py -3 -c "import sys; print(sys.executable)" 2^>nul') do set "ROBOT_PYTHON=%%P"
if defined ROBOT_PYTHON goto validate_python
for /f "delims=" %%P in ('python -c "import sys; print(sys.executable)" 2^>nul') do set "ROBOT_PYTHON=%%P"
if defined ROBOT_PYTHON goto validate_python

rem Support per-user installations even without a launcher or PATH entry.
for /d %%D in ("%LOCALAPPDATA%\Python\pythoncore-*" "%LOCALAPPDATA%\Programs\Python\Python*") do (
    if exist "%%~D\python.exe" (
        set "ROBOT_PYTHON=%%~D\python.exe"
        goto validate_python
    )
)
echo Python 3 was not found. Install Python 3 with the launcher or add it to PATH.
echo You can also set ROBOT_PYTHON to the full path of your python.exe.
pause
exit /b 1

:validate_python
"%ROBOT_PYTHON%" -c "import sys; sys.exit(sys.version_info.major != 3)" >nul 2>&1
if errorlevel 1 (
    echo Cannot run Python 3 using "%ROBOT_PYTHON%".
    echo Check your Python installation or the ROBOT_PYTHON override.
    pause
    exit /b 1
)
"%ROBOT_PYTHON%" -X utf8 "%GUI_DIR%denso_robot_ui\main.py" %*
if errorlevel 1 (
    echo.
    echo The GUI exited with an error. See the message above.
    pause
    exit /b 1
)
endlocal
