#!/usr/bin/env zsh
# Builds the firmware with each feature switch in config.h flipped, one at a time, to be sure both settings of every
# switch still compile without warnings. Each variant gets its own folder under build-switches/ (git-ignored).
#   zsh test/build_switches.sh            # all of them
#   zsh test/build_switches.sh REMOTE_ENABLE=1
set -e
cd "${0:A:h}/.."
export PICO_SDK_PATH="${PICO_SDK_PATH:-$HOME/Developer/pico-sdk}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$HOME/.pico-sdk/toolchain/14_2_Rel1}"
export PATH="$PICO_TOOLCHAIN_PATH/bin:/opt/homebrew/bin:$PATH"
for s in /Library/Developer/CommandLineTools/SDKs/MacOSX26*.sdk(N); do export SDKROOT=$s; done
PT=$(dirname "$(find "$HOME/.pico-sdk/picotool" -name picotoolConfig.cmake | head -1)")
variants=("$@")
(( ${#variants} )) || variants=(VBAT_SENSE=0 VBAT_SENSE=1 REMOTE_ENABLE=0 REMOTE_ENABLE=1 SOLAR_SENSE=0 SOLAR_SENSE=1
                              BODY_COMPASS=0 BODY_COMPASS=1 SCREEN_ROT_FLIP=1 "REMOTE_ENABLE=1;VBAT_SENSE=0;SOLAR_SENSE=0;BODY_COMPASS=0")
bad=0
for v in $variants; do
    dir="build-switches/${v//[;=]/_}"
    cmake -S . -B "$dir" -G Ninja -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=pico2_w -Dpicotool_DIR="$PT" \
        -DPP_DEFINES="$v" > /dev/null 2>&1
    if out=$(cmake --build "$dir" --target satellite 2>&1); then
        w=$(print -r -- "$out" | grep -c "warning:" || true)
        print "built   $v  ($w warnings)"
        (( w == 0 )) || { print -r -- "$out" | grep "warning:"; bad=1; }
    else
        print "FAILED  $v"; print -r -- "$out" | grep -E "error|warning" | head -20; bad=1
    fi
done
exit $bad
