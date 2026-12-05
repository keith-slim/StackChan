#pragma once
#include <esp_lcd_panel_io.h>
#include <string>
#include <mutex>
#include <functional>

namespace stackchan::sd {
// CoreS3 LCD and SD share SPI3 (SCLK=36, MOSI=37) and GPIO35
// (LCD D/C output / SD MISO input). SD access is serialized with LVGL,
// and the display's queued SPI transfers are drained before pin switching.
struct Config {
    esp_lcd_panel_io_handle_t display_io = nullptr;
    std::mutex* camera_mutex = nullptr; // SD skips if capture currently owns it.
    void* power_context = nullptr;
    bool (*set_power)(void*, bool) = nullptr;
};
void Configure(const Config& config);
// Run one local file operation while the shared bus is mounted.
// Deferred background writes can decline a busy storage/display lock.
bool WithMountedCard(bool (*operation)(const char* root, void*), void* context, bool try_only = false);
// Execute the final PMIC command only when no SD transaction owns the bus.
bool TryWhenIdle(bool (*callback)(void*), void* context);
// Relative paths only; no absolute paths, traversal, or arbitrary mounts.
bool ReadFile(const char* relative_path, std::string& contents);
bool WriteFile(const char* relative_path, const std::string& contents);
// One previous valid generation, using the S3-stackchan stage/rollback scheme.
// Primary: /sdcard/config.json; backup: /sdcard/Backup/config.json.
enum class ConfigValidity { Valid, Invalid, Foreign };
using ConfigValidator = std::function<ConfigValidity(const std::string&)>;
// Search primary and backups for a semantically valid candidate without writing SD.
bool ReadConfig(std::string& contents, const ConfigValidator& validate);
bool WriteConfig(const std::string& contents);
// Compare and, if necessary, replace the snapshot in one mounted session.
// A mount/read error is not an absent file. Validate an existing generation
// before any write or recovery; never overwrite another configuration format.
enum class ConfigSyncResult { Failed, Unchanged, Updated };
ConfigSyncResult SyncConfig(const std::string& contents, const ConfigValidator& validate);
} // namespace stackchan::sd
