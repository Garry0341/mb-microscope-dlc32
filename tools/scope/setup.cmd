@echo off
cd /d "%~dp0"
if not exist .venv\Scripts\python.exe (
    python -m venv .venv
    if errorlevel 1 goto done
)
.venv\Scripts\python.exe -c "import numpy,esptool;assert esptool.__version__=='4.8.1'" 2>nul
if errorlevel 1 (
    .venv\Scripts\python.exe -m pip install --disable-pip-version-check "esptool==4.8.1" "numpy>=1.26,<3"
    if errorlevel 1 goto done
)
.venv\Scripts\python.exe commission.py
:done
pause
