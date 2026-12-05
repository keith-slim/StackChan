#pragma once
namespace stackchan::sd {
// Restore an empty NVS partition or resume a previously journaled restore.
// The caller must reboot after a successful restoration, before application setup.
bool RestoreNvsIfEmpty();
// Copy every committed key, namespace and value type to the S3-style
// /sdcard/config.json with /sdcard/Backup/config.json as the previous version.
// Returns false when there are no NVS keys, SD is absent, or an error occurs.
bool BackupNvsIfChanged();
} // namespace stackchan::sd
