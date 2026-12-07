#!/usr/bin/env zsh
# Once per Pico 2 W, over the USB cable: give the flash two slots (A and B, partitions.json) and load the firmware.
# After this, new builds go over Wi-Fi: python3 tools/flash_wifi.py (from the repo root)
#
# Hold BOOTSEL while plugging the Pico in (or it is running this firmware: picotool can reboot it), then run this.
# It wipes the whole flash, including Bluetooth pairings.
set -e
cd "${0:A:h}"
PICOTOOL=$(find "$HOME/.pico-sdk/picotool" -name picotool -type f -perm +111 | head -1)
[[ -x "$PICOTOOL" ]] || { echo "picotool not found under ~/.pico-sdk/picotool"; exit 1; }
[[ -f build/satellite.uf2 ]] || ./build.sh
"$PICOTOOL" partition create partitions.json build/partitions.uf2
"$PICOTOOL" reboot -f -u 2>/dev/null || true   # running firmware: into BOOTSEL. Already there: nothing to do
sleep 2
"$PICOTOOL" erase -a
"$PICOTOOL" load build/partitions.uf2
"$PICOTOOL" reboot -u                            # BOOTSEL again, now reading the new table
sleep 2
"$PICOTOOL" partition info
"$PICOTOOL" load -x build/satellite.uf2         # into slot A, then a flash-update boot to start it
echo "done: the satellite runs from slot A. Next time: python3 ../tools/flash_wifi.py"
