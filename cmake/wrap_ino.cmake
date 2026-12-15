# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

# Wraps a .ino sketch as a compilable C++ translation unit without touching
# the original file: prepends the Arduino.h include Arduino's own builder
# would normally inject, then copies the sketch body verbatim.
file(READ "${IN}" SKETCH_CONTENT)
get_filename_component(OUT_DIR "${OUT}" DIRECTORY)
file(MAKE_DIRECTORY "${OUT_DIR}")
file(WRITE "${OUT}" "#include <Arduino.h>\n")
file(APPEND "${OUT}" "${SKETCH_CONTENT}")
