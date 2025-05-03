#!/usr/bin/env bash

# Check if 'build' directory exists
if [ ! -d "build" ]; then
  echo "Build directory not found. Creating it..."
  mkdir build
fi

cd build

# Configure and build
cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -S ..
make

