#pragma once

// Opens the drive controller I2C link. Returns false on failure. When emulate
// is true, the drive is emulated (no-op success).
bool drive_interface_init(bool emulate = false);
