#pragma once

// Opens the drive controller I2C link. The drive_interface class declaration is
// an external dependency (CDFR2026-Program-DriveControl), so the explicit init
// lives in this free function instead of a member. Returns false on failure;
// on desktop the drive is emulated (no-op success).
bool drive_interface_init();
