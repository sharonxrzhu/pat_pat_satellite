// sdkconfig.h - Bluepad32 settings for the Pat Pat remote (stands in for ESP-IDF "menuconfig").
// Adapted from Bluepad32's Pico W example (public domain).
#ifndef PATPAT_SDKCONFIG_H
#define PATPAT_SDKCONFIG_H

#define CONFIG_BLUEPAD32_MAX_DEVICES 1          // one controller drives the satellite
#define CONFIG_BLUEPAD32_MAX_ALLOWLIST 4
#define CONFIG_BLUEPAD32_GAP_SECURITY 1
#define CONFIG_BLUEPAD32_ENABLE_BLE_BY_DEFAULT 1 // Xbox-style controllers (incl. EasySMX X15) use BLE

#define CONFIG_BLUEPAD32_PLATFORM_CUSTOM
#define CONFIG_TARGET_PICO_W

// 1 = errors only, 2 = info (connect / disconnect messages)
#define CONFIG_BLUEPAD32_LOG_LEVEL 1   // errors only (2 = info: "BLE scan -> 1", "Device found" ...)

#endif
