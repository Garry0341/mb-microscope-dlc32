@echo off
cd /d "%~dp0"
if not exist .venv\Scripts\python.exe python -m venv .venv || goto fail
.venv\Scripts\python.exe -c "import numpy" 2>nul || .venv\Scripts\python.exe -m pip install "numpy>=1.26,<3" || goto fail
.venv\Scripts\python.exe server.py
:fail
pause
