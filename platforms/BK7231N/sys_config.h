#pragma once

#include_next "sys_config.h"

// The legacy N default build does not start a BLE application.
// Keep the SDK's Wi-Fi power-save and RF arbitration settings.
#undef CFG_SUPPORT_BLE
#define CFG_SUPPORT_BLE 0
