@echo off
setlocal
python -m pip install -r requirements.txt
python -m PyInstaller --noconfirm --windowed --name NASDataTool run_desktop_app.py
echo Built executable: dist\NASDataTool\NASDataTool.exe
