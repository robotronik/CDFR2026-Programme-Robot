#pragma once

// Opens the drive controller I2C link. Returns false on failure; on desktop the
// drive is emulated (no-op success).
bool drive_interface_init();
