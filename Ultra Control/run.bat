@echo off
setlocal
cd /d "%~dp0"

echo Ultra Control

echo.
set "PIP_DISABLE_PIP_VERSION_CHECK=1"
set "PYTHON_CMD="
where py >nul 2>nul
if not errorlevel 1 (
    set "PYTHON_CMD=py -3"
) else (
    where python >nul 2>nul
    if not errorlevel 1 (
        set "PYTHON_CMD=python"
    )
)

if not defined PYTHON_CMD (
    echo Python was not found.
    echo Install 64-bit Python 3.10 or newer from https://www.python.org/downloads/
    echo Make sure "Add Python to PATH" is enabled during installation.
    goto :error
)

echo Using installed Python:
%PYTHON_CMD% --version
if errorlevel 1 goto :error

%PYTHON_CMD% -c "import PySide6, pyqtgraph, OpenGL, numpy, trimesh, collada" >nul 2>nul
if errorlevel 1 (
    echo.
    echo Installing required packages into this Python user environment...
    %PYTHON_CMD% -m pip install --user -r requirements.txt
    if errorlevel 1 goto :error
)

%PYTHON_CMD% viewer.py
if errorlevel 1 goto :error
exit /b 0

:error
echo.
echo Viewer failed to start. See the error above.
pause
exit /b 1
