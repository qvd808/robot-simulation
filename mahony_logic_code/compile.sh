#!/bin/bash

# Script to compile the Mahony filter shared library on Linux
# Requirements: gcc and x86_64-w64-mingw32-gcc

# Get the directory where the script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
cd "$SCRIPT_DIR"

SRC="sensor_fusion.c sensor_board_ffi.c"
HEADER="sensor_fusion.h"
LIB_NAME="libsensor_fusion"

echo "Compiling for Linux (.so)..."
gcc -shared -o ${LIB_NAME}.so -fPIC $SRC -lm

echo "Compiling for Windows (.dll) using MinGW..."
x86_64-w64-mingw32-gcc -shared -o ${LIB_NAME}.dll $SRC

echo "Done. Libraries generated:"
ls -l ${LIB_NAME}.so ${LIB_NAME}.dll
