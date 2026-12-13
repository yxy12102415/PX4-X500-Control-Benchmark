#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
docker run --rm --network none -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/lab" -w /lab --entrypoint bash pnc-x500:runtime -ec '
 python3 prepare.py
 python3 world.py
 g++ -I/usr/include/eigen3 -std=c++17 -O3 -shared -fPIC bridge.cpp -o out/flight.so'
