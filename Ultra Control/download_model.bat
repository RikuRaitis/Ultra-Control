@echo off
setlocal
cd /d "%~dp0"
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
    pause
    exit /b 1
)
%PYTHON_CMD% assets.py
pause
