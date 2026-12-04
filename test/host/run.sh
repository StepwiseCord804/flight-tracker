#!/usr/bin/env bash
# Builds and runs the parser test on the host. Needs g++ and the ArduinoJson
# library (fetched by `pio run` into .pio/libdeps).
set -euo pipefail
cd "$(dirname "$0")"
ROOT=../..
AJ=$(ls -d $ROOT/.pio/libdeps/*/ArduinoJson/src | head -1)
g++ -std=c++17 -O1 -Wall -Wno-unused-function -I shim -I "$ROOT/src" -I "$AJ" \
    -DARDUINOJSON_ENABLE_ARDUINO_STREAM=1 -DARDUINOJSON_ENABLE_ARDUINO_PRINT=0 -DARDUINOJSON_ENABLE_ARDUINO_STRING=0 -DARDUINOJSON_ENABLE_PROGMEM=0 -include Arduino.h \
    test_parse.cpp "$ROOT/src/parse.cpp" -o /tmp/test_parse
/tmp/test_parse "$@"
g++ -std=c++17 -O1 -Wall -I shim -I "$ROOT/src" -include Arduino.h \
    test_map.cpp "$ROOT/src/map.cpp" -o /tmp/test_map
/tmp/test_map
g++ -std=c++17 -O1 -Wall -Wno-unused-function -I shim -I "$ROOT/src" -I "$AJ" \
    -DARDUINOJSON_ENABLE_ARDUINO_STREAM=1 -DARDUINOJSON_ENABLE_ARDUINO_PRINT=0 \
    -DARDUINOJSON_ENABLE_ARDUINO_STRING=0 -DARDUINOJSON_ENABLE_PROGMEM=0 -include Arduino.h \
    test_route.cpp "$ROOT/src/route.cpp" "$ROOT/src/map.cpp" "$ROOT/src/parse.cpp" -o /tmp/test_route
/tmp/test_route
