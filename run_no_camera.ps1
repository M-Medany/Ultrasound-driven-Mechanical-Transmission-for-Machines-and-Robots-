# IMU-only run (cameras disabled)
$env:ENABLE_CAMERA = '0'
Set-Location $PSScriptRoot
python -u src/main.py
