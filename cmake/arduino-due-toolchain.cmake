# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

# CMake toolchain file for Arduino Due (SAM3X8E, Cortex-M3), cross-compiling
# with the vendored ARM GNU Toolchain (arm-none-eabi-gcc) under toolchain/.
# No Arduino IDE involved.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(ARM_TOOLCHAIN_DIR "${CMAKE_CURRENT_LIST_DIR}/../toolchain/arm-gnu-toolchain-13.2.Rel1-mingw-w64-i686-arm-none-eabi" CACHE PATH "ARM GNU Toolchain root")

set(CMAKE_C_COMPILER   "${ARM_TOOLCHAIN_DIR}/bin/arm-none-eabi-gcc.exe")
set(CMAKE_CXX_COMPILER "${ARM_TOOLCHAIN_DIR}/bin/arm-none-eabi-g++.exe")
set(CMAKE_ASM_COMPILER "${ARM_TOOLCHAIN_DIR}/bin/arm-none-eabi-gcc.exe")
set(CMAKE_OBJCOPY      "${ARM_TOOLCHAIN_DIR}/bin/arm-none-eabi-objcopy.exe" CACHE FILEPATH "objcopy")
set(CMAKE_SIZE         "${ARM_TOOLCHAIN_DIR}/bin/arm-none-eabi-size.exe" CACHE FILEPATH "size")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
