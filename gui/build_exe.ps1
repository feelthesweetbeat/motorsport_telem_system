# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

# Build the tsl_daq GUI into a distributable folder.
#
#   powershell -ExecutionPolicy Bypass -File build_exe.ps1
#
# Produces dist\tsl_daq\ (run tsl_daq.exe) and tsl_daq_win64.zip.
# Requires: pip install pyinstaller
$ErrorActionPreference = "Stop"
$py = "$env:LOCALAPPDATA\Programs\Python\Python311\python.exe"
if (-not (Test-Path $py)) { $py = "python" }

Write-Host "building..." -ForegroundColor Cyan
& $py -m PyInstaller --noconfirm --clean tsl_daq.spec
if ($LASTEXITCODE -ne 0) { throw "PyInstaller failed" }

$zip = "tsl_daq_win64.zip"
if (Test-Path $zip) { Remove-Item $zip }
Compress-Archive -Path "dist\tsl_daq\*" -DestinationPath $zip -CompressionLevel Optimal
$mb = [math]::Round((Get-Item $zip).Length / 1MB, 1)
Write-Host "done: dist\tsl_daq\tsl_daq.exe  and  $zip ($mb MB)" -ForegroundColor Green
