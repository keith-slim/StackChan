#include "voice_settings.h"
#include "application.h"
#include <stackchan/speech_mouth.h>
#include <nvs.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <cstring>
#include <new>

extern "C" void stackchan_nvs_commit_observer(void);

namespace stackchan::stage1::voice {
namespace {
constexpr const char* NS = "sc_voice";
struct TextField { const char* key; char* value; size_t size; };

class VoiceSettingsManager {
public:
    bool Init();
    void Stop();
    const Settings* Current();
    bool Save(const Settings& s, bool explicit_wake_reply_save);
    bool SaveMouthPercent(uint8_t value);
private:
    Settings* current = nullptr;
};
VoiceSettingsManager settings_manager;
}
bool Valid(const Settings& s) {
    if (s.conversation_remark_percent > 100 || s.mouth_percent < speech_mouth::MIN_PERCENT || s.mouth_percent > speech_mouth::MAX_PERCENT ||
        s.snore_min < 1 || s.snore_min > s.snore_max || s.snore_max > 3600 ||
        s.talk_min < 1 || s.talk_min > s.talk_max || s.talk_max > 3600 ||
        s.monologue_min < 1 || s.monologue_min > s.monologue_max ||
        s.monologue_max > 1440) return false;
    return std::memchr(s.morning, 0, sizeof(s.morning)) &&
           std::memchr(s.bedtime, 0, sizeof(s.bedtime)) &&
           std::memchr(s.touch, 0, sizeof(s.touch)) &&
           std::memchr(s.wake_word, 0, sizeof(s.wake_word)) &&
           std::memchr(s.wake_reply, 0, sizeof(s.wake_reply)) &&
           std::memchr(s.timer, 0, sizeof(s.timer)) &&
           std::memchr(s.snore, 0, sizeof(s.snore)) &&
           std::memchr(s.sleep_talk_prompt, 0, sizeof(s.sleep_talk_prompt)) &&
           std::memchr(s.monologue_prompt, 0, sizeof(s.monologue_prompt));
}
bool VoiceSettingsManager::Init() {
    if (current) return true;
    auto* mem = heap_caps_malloc(sizeof(Settings), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) { ESP_LOGW("STAGE1-VOICE", "voice settings disabled: PSRAM unavailable"); return false; }
    current = new(mem) Settings();
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) {
        speech_mouth::SetPercent(current->mouth_percent);
        return true;
    }
    TextField fields[] = {
        {"morning",current->morning,sizeof(current->morning)},
        {"bedtime",current->bedtime,sizeof(current->bedtime)},
        {"touch",current->touch,sizeof(current->touch)},
        {"wakeword",current->wake_word,sizeof(current->wake_word)},
        {"wakereply",current->wake_reply,sizeof(current->wake_reply)},
        {"timer",current->timer,sizeof(current->timer)},
        {"snore",current->snore,sizeof(current->snore)},
        {"talkprompt",current->sleep_talk_prompt,sizeof(current->sleep_talk_prompt)},
        {"monoprompt",current->monologue_prompt,sizeof(current->monologue_prompt)},
    };
    for (const auto& item: fields) {
        size_t len=item.size;
        nvs_get_str(h,item.key,item.value,&len); // Missing keys keep S3 defaults.
    }
    nvs_get_u16(h,"snorelo",&current->snore_min);
    nvs_get_u16(h,"snorehi",&current->snore_max);
    nvs_get_u16(h,"talklo",&current->talk_min);
    nvs_get_u16(h,"talkhi",&current->talk_max);
    nvs_get_u16(h,"monolo",&current->monologue_min);
    nvs_get_u16(h,"monohi",&current->monologue_max);
    uint8_t monologue_enabled = current->monologue_enabled ? 1 : 0;
    nvs_get_u8(h,"monoenable",&monologue_enabled);
    current->monologue_enabled = monologue_enabled != 0;
    nvs_get_u8(h,"mouthpct",&current->mouth_percent);
    nvs_get_u8(h,"remarkpct",&current->conversation_remark_percent);
    nvs_close(h);
    if (!Valid(*current)) {
        ESP_LOGW("STAGE1-VOICE","invalid NVS voice settings; restoring defaults in RAM");
        *current = Settings{};
    }
    speech_mouth::SetPercent(current->mouth_percent);
    return true;
}
void VoiceSettingsManager::Stop() { if(current){current->~Settings();heap_caps_free(current);current=nullptr;} }
const Settings* VoiceSettingsManager::Current() {return current;}
bool VoiceSettingsManager::Save(const Settings& s, bool explicit_wake_reply_save) {
    if(!current||!Valid(s))return false;
    nvs_handle_t h;
    if(nvs_open(NS,NVS_READWRITE,&h)!=ESP_OK)return false;
    esp_err_t err=ESP_OK;
    const struct {const char* key;const char* text;} strings[]={
        {"morning",s.morning},{"bedtime",s.bedtime},
        {"touch",s.touch},{"wakeword",s.wake_word},{"timer",s.timer},
        {"wakereply",s.wake_reply},
        {"snore",s.snore},{"talkprompt",s.sleep_talk_prompt},
        {"monoprompt",s.monologue_prompt},
    };
    for(const auto& field:strings)if(err==ESP_OK)err=nvs_set_str(h,field.key,field.text);
    if(err==ESP_OK)err=nvs_set_u16(h,"snorelo",s.snore_min);
    if(err==ESP_OK)err=nvs_set_u16(h,"snorehi",s.snore_max);
    if(err==ESP_OK)err=nvs_set_u16(h,"talklo",s.talk_min);
    if(err==ESP_OK)err=nvs_set_u16(h,"talkhi",s.talk_max);
    if(err==ESP_OK)err=nvs_set_u16(h,"monolo",s.monologue_min);
    if(err==ESP_OK)err=nvs_set_u16(h,"monohi",s.monologue_max);
    if(err==ESP_OK)err=nvs_set_u8(h,"monoenable",s.monologue_enabled?1:0);
    if(err==ESP_OK)err=nvs_set_u8(h,"mouthpct",s.mouth_percent);
    if(err==ESP_OK)err=nvs_set_u8(h,"remarkpct",s.conversation_remark_percent);
    if(err==ESP_OK)err=nvs_commit(h);
    nvs_close(h);
    if(err==ESP_OK) {
        *current=s;
        Application::GetInstance().ConfigureWakeReply(s.wake_reply, explicit_wake_reply_save);
        speech_mouth::SetPercent(s.mouth_percent);
        stackchan_nvs_commit_observer();
    }
    else ESP_LOGE("STAGE1-VOICE","NVS save failed: %s",esp_err_to_name(err));
    return err==ESP_OK;
}
bool VoiceSettingsManager::SaveMouthPercent(uint8_t value) {
    if (!current || value < speech_mouth::MIN_PERCENT || value > speech_mouth::MAX_PERCENT) return false;
    if (current->mouth_percent == value) return true; // No redundant flash commit.
    // Caller holds the existing LVGL lock; avoid rewriting voice prompt strings.
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t err = nvs_set_u8(h,"mouthpct",value);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGE("STAGE1-VOICE","mouth NVS save failed: %s",esp_err_to_name(err));
        return false;
    }
    current->mouth_percent = value;
    speech_mouth::SetPercent(value);
    // Reuse the existing asynchronous NVS -> SD snapshot, without blocking HTTP.
    stackchan_nvs_commit_observer();
    return true;
}
bool Init() { return settings_manager.Init(); }
void Stop() { settings_manager.Stop(); }
const Settings* Current() { return settings_manager.Current(); }
bool Save(const Settings& s, bool explicit_wake_reply_save) { return settings_manager.Save(s, explicit_wake_reply_save); }
bool SaveMouthPercent(uint8_t value) { return settings_manager.SaveMouthPercent(value); }
}
