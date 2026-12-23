# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

# Runs Gradle from the pinned tools under android\toolchain and nothing else.
#   .\build.ps1                      decoder tests, Python cross-check, lint, and the APK
#   .\build.ps1 <gradle arguments>   any other Gradle task
# -Python names the interpreter that has the GUI's packages.
param(
    [string]$Python = "$env:LOCALAPPDATA\Programs\Python\Python311\python.exe",
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$Tasks
)
$ErrorActionPreference = 'Stop'
$tc = Join-Path $PSScriptRoot 'toolchain'
if (-not (Test-Path $tc)) { throw "No android\toolchain. See android\README.md, 'Toolchain'." }

$env:JAVA_HOME = Join-Path $tc 'jdk-17.0.21.1+2'
$env:ANDROID_HOME = Join-Path $tc 'sdk'
$env:GRADLE_USER_HOME = Join-Path $tc 'gradle-home'

if (-not $Tasks) {
    & $Python (Join-Path $PSScriptRoot 'crosscheck.py') (Join-Path $PSScriptRoot 'decoder\build\crosscheck')
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
    $Tasks = ':decoder:check', ':decoder:crosscheck', ':app:lintDebug', ':app:assembleDebug'
}
& (Join-Path $tc 'gradle-9.9.4\bin\gradle.bat') -p $PSScriptRoot --console=plain @Tasks
exit $LASTEXITCODE
