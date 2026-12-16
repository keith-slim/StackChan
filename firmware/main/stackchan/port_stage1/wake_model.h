#pragma once

#include <cstddef>
#include <cstdint>

#include "micro_wake_word.h"
#include "wake_model_settings.h"

// Runtime wake-word model selection (S3-stackchan equivalent):
// bundled WakeNet models or an uploaded microWakeWord .tflite, chosen in
// the Web UI and persisted in NVS. Micro<->WakeNet switches live;
// WakeNet-to-WakeNet applies after reboot (AFE has no remove API).
namespace stackchan::stage1::wake_model {

struct Status {
    char selected[32]{};      // persisted selection
    char active[32]{};        // detector actually running now
    bool micro_registered = false;
    char micro_name[micro_wake_word::NameBytes]{};
    uint32_t micro_size = 0;
    uint32_t micro_generation = 0;
    bool boot_blocked = false;
    bool reboot_required = false;
    micro_wake_word::Metrics metrics{};
};

Status GetStatus();
// Persist selection and apply what can be applied live. Returns false on
// invalid id or NVS failure. Selecting micro with no registered/blocked
// model keeps WakeNet running (fallback) until a model is registered.
bool Select(const char* model);
// Validate + store an uploaded .tflite (two-slot, header committed last).
// If micro is selected, the new model is loaded live.
bool RegisterMicro(const char* name, const uint8_t* data, size_t size, const char** detail);
// Called once at boot (before AFE init) to evaluate the crash breadcrumb.
void ReportPreviousCrash();

}  // namespace stackchan::stage1::wake_model
