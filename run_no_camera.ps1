$env:ENABLE_CAMERA = '0'
Set-Location (Join-Path $PSScriptRoot 'src')
python -u main.py
