#!/usr/bin/env zsh
# Builds build/satellite.uf2 for the Pico 2 W. Hold BOOTSEL, plug the Pico in, and drag that file onto it.
# ./build.sh pico builds build-pico/satellite.uf2 for an original Pico (RP2040) instead. Same pins.
set -e
cd "${0:A:h}"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$HOME/Developer/pico-sdk}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$HOME/.pico-sdk/toolchain/14_2_Rel1}"
export PATH="$PICO_TOOLCHAIN_PATH/bin:/opt/homebrew/bin:$PATH"
# The Wi-Fi driver needs pioasm built for the Mac, and the newest macOS SDK trips this Mac's linker:
# take the newest one that links (the same as test/run.sh)
for s in /Library/Developer/CommandLineTools/SDKs/MacOSX26*.sdk(N); do export SDKROOT=$s; done
PT=$(dirname "$(find "$HOME/.pico-sdk/picotool" -name picotoolConfig.cmake | head -1)")
BOARD="${1:-pico2_w}"
OUT=build; [[ "$BOARD" != pico2_w ]] && OUT="build-$BOARD"
cmake -S . -B "$OUT" -G Ninja -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD="$BOARD" -Dpicotool_DIR="$PT" > /dev/null
cmake --build "$OUT"
echo "$OUT/satellite.uf2"
