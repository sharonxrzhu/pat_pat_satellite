#!/usr/bin/env zsh
# Compiles the pure logic for the laptop and runs it. Also builds the eyes for the laptop: a picture of every mood
# (build-test/eyes.pgm) and the library the ground station's pretend satellite draws with (build-test/libeyes.dylib).
set -e
cd "${0:A:h}/.."
mkdir -p build-test
# The newest macOS SDK trips this Mac's linker, so take the newest one that links
for s in /Library/Developer/CommandLineTools/SDKs/MacOSX26*.sdk; do export SDKROOT=$s; done
cc -O2 -Wall -Wextra -o build-test/render_eyes test/render_eyes.c src/eyes.c -lm
./build-test/render_eyes build-test/eyes.pgm
cc -O2 -Wall -Wextra -shared -fPIC -o build-test/libeyes.dylib src/eyes.c -lm
cc -O2 -Wall -Wextra -o build-test/test_logic test/test_logic.c src/foc_math.c src/pointing.c src/wings.c -lm
./build-test/test_logic
cc -O2 -Wall -Wextra -o build-test/test_compass test/test_compass.c src/compass.c -lm
./build-test/test_compass
