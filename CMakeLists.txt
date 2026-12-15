# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

cmake_minimum_required(VERSION 3.20)

# --- The cmake that is allowed to configure this tree -----------------------
# This project builds with the cmake vendored under toolchain/, alongside the
# pinned ninja and ARM GNU toolchain - the point being that a checkout plus
# toolchain/ is the whole build, independent of what is installed on the host.
#
# A bare `cmake` on PATH is NOT that cmake. On 2026-11-01 MSYS2 added its bin
# directory to the MACHINE PATH, which outranks every user PATH entry, so
# `cmake` became MSYS2's. It reconfigured this tree: CMAKE_ROOT moved to
# C:/msys64/ucrt64/share/cmake, and C:/msys64/ucrt64/bin/cmake.exe was baked
# into build.ninja as the .ino wrapping step below, which runs ${CMAKE_COMMAND}
# on every build. Both were 4.4.3, so nothing broke - the build just stopped
# being self-contained, and did so silently. Hence a hard failure here.
set(TSL_PINNED_CMAKE
    "${CMAKE_CURRENT_LIST_DIR}/toolchain/cmake-4.4.3-windows-x86_64/bin/cmake.exe")
option(TSL_ALLOW_ANY_CMAKE "Configure with a cmake from outside toolchain/" OFF)
if(NOT TSL_ALLOW_ANY_CMAKE)
    get_filename_component(_tsl_tc  "${CMAKE_CURRENT_LIST_DIR}/toolchain" REALPATH)
    get_filename_component(_tsl_run "${CMAKE_COMMAND}" REALPATH)
    string(TOLOWER "${_tsl_tc}"  _tsl_tc)
    string(TOLOWER "${_tsl_run}" _tsl_run)
    string(FIND "${_tsl_run}" "${_tsl_tc}/" _tsl_pos)
    if(NOT _tsl_pos EQUAL 0)
        message(FATAL_ERROR
            "Wrong cmake for this project.\n"
            "  running : ${CMAKE_COMMAND}\n"
            "  use     : ${TSL_PINNED_CMAKE}\n"
            "\n"
            "This project pins cmake, ninja and the ARM toolchain under "
            "toolchain/ so the build does not depend on the host. Configure "
            "with the path above (build.ps1 does it for you), or pass "
            "-DTSL_ALLOW_ANY_CMAKE=ON to override deliberately.")
    endif()
endif()

project(tsl_daq_tlm_hud C CXX ASM)

# arm-none-eabi ships no dlltool, so CMake's binutils search falls through to
# PATH and caches whatever host one it finds - MSYS2's, as of 2026-11-01. The
# bare-metal ARM link never uses it (build.ninja does not mention it), but a
# host path sitting in the cache is the very leak toolchain/ exists to stop.
# Force it to the same NOTFOUND that CMAKE_TAPI already reports for an absent
# tool. The search re-runs each configure, so this re-forces each time.
set(CMAKE_DLLTOOL "CMAKE_DLLTOOL-NOTFOUND" CACHE FILEPATH
    "dlltool: unused on bare-metal ARM" FORCE)

# --- Vendored sources ------------------------------------------------------
set(CORE_ROOT   ${CMAKE_SOURCE_DIR}/third_party/ArduinoCore-sam)
set(VARIANT_DIR ${CORE_ROOT}/variants/arduino_due_x)
set(I2CDEV_DIR  ${CMAKE_SOURCE_DIR}/third_party/I2Cdev)
set(MPU9150_DIR ${CMAKE_SOURCE_DIR}/third_party/MPU9150)
set(DUETIMER_DIR ${CMAKE_SOURCE_DIR}/third_party/DueTimer)
set(HUD_DIR     ${CMAKE_SOURCE_DIR}/third_party/WiseChipHUD)
set(SPI_DIR     ${CORE_ROOT}/libraries/SPI/src)
set(SD_DIR      ${CMAKE_SOURCE_DIR}/third_party/SD/src)

file(GLOB CORE_SOURCES
    ${CORE_ROOT}/cores/arduino/*.c
    ${CORE_ROOT}/cores/arduino/*.cpp
)
# The Due's native USB stack (SerialUSB, USBCON) is intentionally not built:
# the sketch only uses Serial1/Serial2 (UART/USART), which are independent
# of USBCON. This keeps the build simpler without changing sketch behavior.

file(GLOB VARIANT_SOURCES
    ${VARIANT_DIR}/variant.cpp
)

file(GLOB WIRE_SOURCES
    ${CORE_ROOT}/libraries/Wire/src/*.cpp
)

file(GLOB I2CDEV_SOURCES  ${I2CDEV_DIR}/*.cpp)
file(GLOB MPU9150_SOURCES ${MPU9150_DIR}/*.cpp)
file(GLOB DUETIMER_SOURCES ${DUETIMER_DIR}/*.cpp)
file(GLOB HUD_SOURCES      ${HUD_DIR}/*.cpp)
file(GLOB SPI_SOURCES     ${SPI_DIR}/*.cpp)
file(GLOB SD_SOURCES
    ${SD_DIR}/*.cpp
    ${SD_DIR}/utility/*.cpp
)

# --- Sketch wrapping (no logic changes; see cmake/wrap_ino.cmake) ----------
set(SKETCH_IN  ${CMAKE_SOURCE_DIR}/tsl_daq_tlm_hud.ino CACHE FILEPATH "Sketch (.ino) to build")
set(SKETCH_OUT ${CMAKE_BINARY_DIR}/generated/tsl_daq_tlm_hud.cpp)

add_custom_command(
    OUTPUT ${SKETCH_OUT}
    COMMAND ${CMAKE_COMMAND} -DIN=${SKETCH_IN} -DOUT=${SKETCH_OUT} -P ${CMAKE_SOURCE_DIR}/cmake/wrap_ino.cmake
    DEPENDS ${SKETCH_IN} ${CMAKE_SOURCE_DIR}/cmake/wrap_ino.cmake
    COMMENT "Wrapping tsl_daq_tlm_hud.ino as a C++ translation unit"
)

# --- Target ------------------------------------------------------------
add_executable(${PROJECT_NAME}
    ${CORE_SOURCES}
    ${VARIANT_SOURCES}
    ${WIRE_SOURCES}
    ${I2CDEV_SOURCES}
    ${MPU9150_SOURCES}
    ${DUETIMER_SOURCES}
    ${HUD_SOURCES}
    ${SPI_SOURCES}
    ${SD_SOURCES}
    ${SKETCH_OUT}
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}          # sketch-local headers
    ${CORE_ROOT}/cores/arduino
    ${VARIANT_DIR}
    ${CORE_ROOT}/libraries/Wire/src
    ${I2CDEV_DIR}
    ${MPU9150_DIR}
    ${DUETIMER_DIR}
    ${HUD_DIR}
    ${SPI_DIR}
    ${SD_DIR}
    ${SD_DIR}/utility
    # libsam's low-level headers come last: on a case-insensitive filesystem,
    # libsam/include/spi.h (chip register driver) would otherwise shadow the
    # Arduino SPI library's SPI.h (SPIClass) for any angle-bracket #include <SPI.h>
    ${CORE_ROOT}/system/libsam
    ${CORE_ROOT}/system/libsam/include
    ${CORE_ROOT}/system/CMSIS/CMSIS/Include
    ${CORE_ROOT}/system/CMSIS/Device/ATMEL
)

set(DUE_COMMON_DEFS
    __SAM3X8E__
    F_CPU=84000000L
    ARDUINO=10819
    ARDUINO_SAM_DUE
    ARDUINO_ARCH_SAM
)
target_compile_definitions(${PROJECT_NAME} PRIVATE ${DUE_COMMON_DEFS})

set(DUE_ARCH_FLAGS -mcpu=cortex-m3 -mthumb)

target_compile_options(${PROJECT_NAME} PRIVATE
    ${DUE_ARCH_FLAGS}
    -g -Os -w -ffunction-sections -fdata-sections -nostdlib -MMD
    $<$<COMPILE_LANGUAGE:C>:-std=gnu11 -Dprintf=iprintf>
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++11 -fno-threadsafe-statics -fno-rtti -fno-exceptions>
)

set(LINKER_SCRIPT ${VARIANT_DIR}/linker_scripts/gcc/flash.ld)
set(LIBSAM_A ${VARIANT_DIR}/libsam_sam3x8e_gcc_rel.a)

target_link_options(${PROJECT_NAME} PRIVATE
    ${DUE_ARCH_FLAGS}
    -Os
    -T${LINKER_SCRIPT}
    -Wl,-Map=${CMAKE_BINARY_DIR}/${PROJECT_NAME}.map
    -Wl,--cref -Wl,--check-sections -Wl,--gc-sections
    -Wl,--entry=Reset_Handler
    -Wl,--unresolved-symbols=report-all
    -Wl,--warn-common -Wl,--warn-section-align
    -Wl,--start-group
    -Wl,-u,_sbrk -Wl,-u,link -Wl,-u,_close -Wl,-u,_fstat -Wl,-u,_isatty
    -Wl,-u,_lseek -Wl,-u,_read -Wl,-u,_write -Wl,-u,_exit -Wl,-u,kill -Wl,-u,_getpid
)

target_link_libraries(${PROJECT_NAME} PRIVATE
    ${LIBSAM_A}
    m
    gcc
    -Wl,--end-group
)

set_target_properties(${PROJECT_NAME} PROPERTIES SUFFIX ".elf")

# --- .bin output + size report ---------------------------------------------
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary
        $<TARGET_FILE:${PROJECT_NAME}>
        ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} -A $<TARGET_FILE:${PROJECT_NAME}>
    COMMENT "Generating ${PROJECT_NAME}.bin and reporting size"
)

# --- Flash target (Due Programming Port via BOSSA) --------------------------
# Mirrors platform.txt's bossac invocation for the arduino_due_x_dbg (Programming
# Port) board definition. The Programming Port's 16U2 only puts the SAM3X8E into
# its SAM-BA bootloader after a 1200 baud open/close "touch", so do that first.
# BOSSA 1.9.1 treats -U and -b as optional-value options, so their values must be
# attached (--usb-port=false, --boot=1); the .bin is the sole positional FILE arg.
# SERIAL_PORT must be set: cmake -DSERIAL_PORT=COM5 ... then build the flash target.
#
# DO NOT ADD -R. Tested both ways on this board, 2026-09-30, flash otherwise
# identical:
#   without -R : flash verifies -> COM11 silent -> opening COM10 resets it and
#                it boots and streams normally.
#   with -R    : flash verifies -> COM11 silent -> opening COM10 does NOTHING,
#                and `bossac -i` without a touch reports "No device found", so
#                the chip is neither running the sketch NOR sitting in ROM
#                SAM-BA. It is wedged and only a 1200-baud touch recovers it.
# BOSSA's -R writes RSTC_CR = 0xa500000d (PROCRST|PERRST|EXTRST); asserting
# EXTRST is the likely culprit. Both cases print "Verify successful" and "Set
# boot flash true", so the flash log tells you nothing - the board just dies.
# Trade-off accepted: without -R the board needs one reset after flashing (open
# COM10, or power-cycle) before it runs. That is the extra step; taking it back
# out costs you a wedged board.
set(BOSSAC_EXE ${CMAKE_SOURCE_DIR}/toolchain/bossac/bossac.exe)
if(DEFINED SERIAL_PORT)
    add_custom_target(flash
        COMMAND powershell.exe -NoProfile -Command "$p = New-Object System.IO.Ports.SerialPort ${SERIAL_PORT},1200; $p.Open(); $p.Close(); Start-Sleep -Milliseconds 1500"
        COMMAND ${BOSSAC_EXE} -i -d --port=${SERIAL_PORT} --usb-port=false -e -w -v --boot=1 ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.bin
        DEPENDS ${PROJECT_NAME}
        COMMENT "Flashing ${PROJECT_NAME}.bin to ${SERIAL_PORT} via BOSSA"
        VERBATIM
    )
else()
    add_custom_target(flash
        COMMAND ${CMAKE_COMMAND} -E echo "Set -DSERIAL_PORT=COMx at configure time to enable the flash target"
    )
endif()
