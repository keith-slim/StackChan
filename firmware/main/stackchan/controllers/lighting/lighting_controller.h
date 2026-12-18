#pragma once
#include <cstdint>
namespace stackchan::stage1 {
// Existing LVGL lock is required for Web test requests and per-frame updates.
bool RequestRgbTest(const char* name);
// Also retries a pending conversation-light request; no additional task.
void TickRgbTest(bool allowed, bool shutdown);
void SetConversationLighting(uint8_t red, uint8_t green, uint8_t blue);
void SetConversationRandomLighting();
void ReleaseConversationLighting();
} // namespace stackchan::stage1
