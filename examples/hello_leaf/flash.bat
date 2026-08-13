@echo off
cd /d "%~dp0"
call H:\file\espidf\frameworks\esp-idf-v5.4.4\export.bat >nul 2>&1
set IDF_PYTHON_ENV_PATH=H:\file\espidf\python_env\idf5.4_py3.11_env
H:\file\espidf\python_env\idf5.4_py3.11_env\Scripts\python.exe H:\file\espidf\frameworks\esp-idf-v5.4.4\tools\idf.py -p COM34 flash
pause
