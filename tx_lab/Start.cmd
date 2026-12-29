@echo off
setlocal
cd /d "%~dp0"
set "PYTHONDONTWRITEBYTECODE=1"
set "BUNDLED=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if exist "%BUNDLED%" (
  "%BUNDLED%" -c "import numpy, tkinter" >nul 2>&1
  if not errorlevel 1 goto bundled
)
py -3 -c "import numpy, tkinter" >nul 2>&1
if not errorlevel 1 goto launcher
python -c "import numpy, tkinter" >nul 2>&1
if not errorlevel 1 goto normal
echo Install Python 3.10+ x64 with Tcl/Tk, then run py -3 -m pip install numpy
pause
exit /b 1
:bundled
"%BUNDLED%" live.py
goto done
:launcher
py -3 live.py
goto done
:normal
python live.py
:done
if errorlevel 1 pause
