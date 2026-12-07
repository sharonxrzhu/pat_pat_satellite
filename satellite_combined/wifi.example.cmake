# Copy this to wifi.local.cmake (git ignores that file) to have the satellite join your Wi-Fi network
# instead of making its own "PatPat-Sat" network. WPA2 personal only (not eduroam); a phone hotspot works.
# Rebuild after changing it: ./build.sh
set(WIFI_SSID "your network name")
set(WIFI_PASSWORD "your password")
