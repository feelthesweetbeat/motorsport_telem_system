# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

<#
.SYNOPSIS
    Configure, build and flash the Due firmware with the vendored toolchain.

.DESCRIPTION
    This script never consults PATH. On 2026-11-01 MSYS2 put its bin directory
    on the MACHINE PATH - which outranks every user PATH entry - and bare
    `cmake` silently became MSYS2's for the whole machine. It reconfigured the
    build tree and baked itself into build.ninja. Both were 4.4.3, so nothing
    broke; the build merely stopped being self-contained, without saying so.

    CMakeLists.txt now refuses a cmake from outside toolchain/. This script
    supplies the right one, so in normal use that refusal never has to fire.

    The cmake this project uses, and the only one it accepts:
        toolchain\cmake-4.4.3-windows-x86_64\bin\cmake.exe

.EXAMPLE
    .\build.ps1
.EXAMPLE
    .\build.ps1 -Flash -Port COM10
.EXAMPLE
    .\build.ps1 -Reconfigure
#>
[CmdletBinding()]
param(
    # Due programming port. Baked into the flash target at configure time, so
    # changing it forces a re-configure.
    [string] $Port = 'COM10',

    [switch] $Flash,

    # Throw the build tree away and configure from scratch.
    [switch] $Reconfigure,

    [ValidateSet('Debug', 'Release', 'RelWithDebInfo', 'MinSizeRel')]
    [string] $BuildType = 'Debug'
)

$ErrorActionPreference = 'Stop'

$root  = $PSScriptRoot
$cmake = Join-Path $root 'toolchain\cmake-4.4.3-windows-x86_64\bin\cmake.exe'
$ninja = Join-Path $root 'toolchain\ninja\ninja.exe'
$build = Join-Path $root 'build'

foreach ($tool in @($cmake, $ninja)) {
    if (-not (Test-Path -LiteralPath $tool)) {
        throw "Vendored tool missing: $tool`nThe toolchain/ directory is part of the build, not optional."
    }
}

Write-Host "cmake : $cmake" -ForegroundColor DarkGray
Write-Host "ninja : $ninja" -ForegroundColor DarkGray

if ($Reconfigure -and (Test-Path -LiteralPath $build)) {
    Write-Host "Removing $build" -ForegroundColor DarkGray
    Remove-Item -LiteralPath $build -Recurse -Force
}

# SERIAL_PORT is fixed when the flash target is generated, so a different -Port
# needs a fresh configure or it would quietly flash the old one.
$cache = Join-Path $build 'CMakeCache.txt'
$portChanged = $false
if (Test-Path -LiteralPath $cache) {
    $line = Select-String -LiteralPath $cache -Pattern '^SERIAL_PORT:.*=(.*)$' -ErrorAction SilentlyContinue
    if ($line) {
        $have = $line.Matches[0].Groups[1].Value.Trim()
        if ($have -ne $Port) {
            Write-Host "SERIAL_PORT changed ($have -> $Port); re-configuring" -ForegroundColor Yellow
            $portChanged = $true
        }
    }
}

if ($portChanged -or -not (Test-Path -LiteralPath (Join-Path $build 'build.ninja'))) {
    & $cmake -S $root -B $build -G Ninja `
        "-DCMAKE_MAKE_PROGRAM=$ninja" `
        '-DCMAKE_TOOLCHAIN_FILE=cmake/arduino-due-toolchain.cmake' `
        "-DCMAKE_BUILD_TYPE=$BuildType" `
        "-DSERIAL_PORT=$Port"
    if ($LASTEXITCODE -ne 0) { throw "configure failed ($LASTEXITCODE)" }
}

& $cmake --build $build
if ($LASTEXITCODE -ne 0) { throw "build failed ($LASTEXITCODE)" }

$bin = Join-Path $build 'tsl_daq_tlm_hud.bin'
if (Test-Path -LiteralPath $bin) {
    Write-Host ("built {0} ({1:N0} bytes)" -f $bin, (Get-Item $bin).Length) -ForegroundColor Green
}

if ($Flash) {
    # The flash target deliberately omits bossac's -R: it wedges this board.
    # Reset once after flashing (open the programming port, or power-cycle).
    & $cmake --build $build --target flash
    if ($LASTEXITCODE -ne 0) { throw "flash failed ($LASTEXITCODE)" }
    Write-Host "Flashed. Reset the board once before expecting telemetry." -ForegroundColor Green
}
