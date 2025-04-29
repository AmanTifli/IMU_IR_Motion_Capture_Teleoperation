#!/usr/bin/env bash

cd build
cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -S .. 
make
