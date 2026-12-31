@echo off
setlocal
rem An SVG dropped on this file opens in the generator.
py -3 -X utf8 "%~dp0main.py" %*
if errorlevel 1 (
    echo.
    echo The flow line generator did not start. See the message above.
    echo It needs Python 3 with PySide6 and numpy: py -3 -m pip install PySide6 numpy
    pause
)
endlocal
