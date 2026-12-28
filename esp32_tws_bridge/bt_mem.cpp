#include <esp32-hal-bt.h>

// initArduino() frees a Bluetooth region when the matching function returns
// false. The A2DP headers mark both Classic and BLE as in use, so both
// regions stay reserved. This bridge is Classic-only. The BLE region is
// internal RAM the Classic host needs while a scan starts it. Without that
// RAM the host writes through a null pointer and the chip reboots.
extern "C" bool btClassicInUse() { return true; }
extern "C" bool bleInUse() { return false; }
