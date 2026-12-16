#include "wifi_board.h"
#include "cores3_audio_codec.h"
#include "display/lcd_display.h"
#include "stackchan_display.h"
#include "application.h"
#include "config.h"
#include "i2c_device.h"
#include "axp2101.h"
#include "settings.h"
#include "stackchan/config/charge_protection.h"
#include "stackchan/config/low_battery.h"
#include <atomic>
#include <nvs.h>

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <wifi_station.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_ili9341.h>
#include <esp_timer.h>
#include <algorithm>
#include <mutex>
#include "stackchan_camera.h"
#include <stackchan/port_stage1/sensor_monitor.h>
#include "stackchan_perception.h"
#include "stackchan/storage/cores3_sd.h"
#include "hal_bridge.h"
#include <hal/hal.h>

#define TAG "M5Stack-StackChan-Board"

#define XPOWERS_AXP2101_ICC_CHG_SET (0x62)

extern "C" void stackchan_nvs_commit_observer(void);
namespace stackchan::charge {
namespace {
constexpr char kNamespace[] = "sc_charge";
constexpr char kKey[] = "policy";
std::atomic<int> desired{-1};
std::atomic<int> applied{-1};
}
void Load() {
    nvs_handle_t handle = 0;
    int32_t stored = Pack(Settings{});
    auto err = nvs_open(kNamespace, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        err = nvs_get_i32(handle, kKey, &stored);
        nvs_close(handle);
    }
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        desired.store(Pack(Settings{}));
    } else if (err == ESP_OK && ValidPacked(stored)) {
        desired.store(stored);
    } else {
        ESP_LOGW(TAG, "Charge protection settings unavailable: %s; no automatic switching",
                 esp_err_to_name(err));
        desired.store(-1);
    }
}
Settings Get() {
    const int value = desired.load();
    return ValidPacked(value) ? Unpack(value) : Settings{};
}
bool Loaded() { return desired.load() >= 0; }
bool Save(Settings s) {
    if (!Valid(s)) return false;
    const int packed = Pack(s);
    if (desired.load() == packed) return true;
    nvs_handle_t handle = 0;
    auto err = nvs_open(kNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) return false;
    err = nvs_set_i32(handle, kKey, packed);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) return false;
    desired.store(packed);
    stackchan_nvs_commit_observer();
    return true;
}
int Applied() { return applied.load(); }
void ReportApplied(int value) { applied.store(value); }
} // namespace stackchan::charge

namespace {

struct LcdInitCommand {
    uint8_t command;
    uint8_t data[15];
    uint8_t data_size;
    uint16_t delay_ms;
};

constexpr LcdInitCommand kIli9342eInitCommands[] = {
    {0xDD, {0x01}, 1, 0},
    {0x3A, {0x55}, 1, 0},
    {0x21, {}, 0, 0},
    {0x36, {0x08}, 1, 0},
    {0xD5, {0x00}, 1, 0},
    {0xB1, {0x22}, 1, 0},
    {0xC8, {0x38}, 1, 0},
    {0xCB, {0x1C}, 1, 0},
    {0xC9, {0x1A}, 1, 0},
    {0xCA, {0x1A}, 1, 0},
    {0xB7, {0x5A, 0x41, 0x11, 0x19}, 4, 0},
    {0xE4, {0x04, 0x08, 0x11, 0x06, 0x12, 0x07, 0x3A, 0x76, 0x47, 0x07, 0x0F, 0x0A, 0x11, 0x19, 0x05}, 15, 0},
    {0xE5, {0x02, 0x03, 0x07, 0x06, 0x12, 0x07, 0x36, 0x5F, 0x48, 0x06, 0x10, 0x0C, 0x16, 0x14, 0x09}, 15, 0},
    {0x11, {}, 0, 120},
    {0x29, {}, 0, 120},
};

constexpr bool IsCameraDvpPin(gpio_num_t pin)
{
    return pin == CAMERA_PIN_D0 || pin == CAMERA_PIN_D1 || pin == CAMERA_PIN_D2 || pin == CAMERA_PIN_D3 ||
           pin == CAMERA_PIN_D4 || pin == CAMERA_PIN_D5 || pin == CAMERA_PIN_D6 || pin == CAMERA_PIN_D7 ||
           pin == CAMERA_PIN_VSYNC || pin == CAMERA_PIN_HREF || pin == CAMERA_PIN_PCLK;
}

// Do not copy the S3-stackchan SDMMC mapping here: its GPIO42 D0 conflicts
// directly with the CoreS3 camera's GPIO42 D3.
static_assert(!IsCameraDvpPin(SD_SPI_MOSI_GPIO));
static_assert(!IsCameraDvpPin(SD_SPI_MISO_GPIO));
static_assert(!IsCameraDvpPin(SD_SPI_CLK_GPIO));
static_assert(!IsCameraDvpPin(SD_SPI_CS_GPIO));

esp_err_t ApplyIli9342eInit(esp_lcd_panel_io_handle_t panel_io)
{
    for (const auto& init_command : kIli9342eInitCommands) {
        const void* data = init_command.data_size == 0 ? nullptr : init_command.data;
        esp_err_t err    = esp_lcd_panel_io_tx_param(panel_io, init_command.command, data, init_command.data_size);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ILI9342E command 0x%02X failed: %s", init_command.command, esp_err_to_name(err));
            return err;
        }
        if (init_command.delay_ms != 0) {
            vTaskDelay(pdMS_TO_TICKS(init_command.delay_ms));
        }
    }
    return ESP_OK;
}

}  // namespace

class Pmic : public Axp2101 {
public:
    /**
     * @brief axp2101 charge currnet voltage parameters.
     */
    typedef enum __xpowers_axp2101_chg_curr {
        XPOWERS_AXP2101_CHG_CUR_0MA,
        XPOWERS_AXP2101_CHG_CUR_100MA = 4,
        XPOWERS_AXP2101_CHG_CUR_125MA,
        XPOWERS_AXP2101_CHG_CUR_150MA,
        XPOWERS_AXP2101_CHG_CUR_175MA,
        XPOWERS_AXP2101_CHG_CUR_200MA,
        XPOWERS_AXP2101_CHG_CUR_300MA,
        XPOWERS_AXP2101_CHG_CUR_400MA,
        XPOWERS_AXP2101_CHG_CUR_500MA,
        XPOWERS_AXP2101_CHG_CUR_600MA,
        XPOWERS_AXP2101_CHG_CUR_700MA,
        XPOWERS_AXP2101_CHG_CUR_800MA,
        XPOWERS_AXP2101_CHG_CUR_900MA,
        XPOWERS_AXP2101_CHG_CUR_1000MA,
    } xpowers_axp2101_chg_curr_t;

    // Power Init
    Pmic(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : Axp2101(i2c_bus, addr)
    {
        uint8_t data = ReadReg(0x90);
        data |= 0b10110100;
        WriteReg(0x90, data);
        // WriteReg(0x99, (0b11110 - 5));
        WriteReg(0x97, (0b11110 - 2));
        WriteReg(0x69, 0b00110101);
        WriteReg(0x30, 0b111111);
        WriteReg(0x90, 0xBF);
        WriteReg(0x94, 33 - 5);
        WriteReg(0x95, 33 - 5);
        WriteReg(0x27, 0x00);

        auto ret = setChargerConstantCurr(XPOWERS_AXP2101_CHG_CUR_700MA);
        if (!ret) {
            ESP_LOGE(TAG, "Set charge current failed");
        } else {
            ESP_LOGI(TAG, "Set charge current success");
        }

        SetBrightness(0);
    }

    void SetBrightness(uint8_t brightness)
    {
        if (brightness == 0) {
            // DLDO1 off
            uint8_t val = ReadReg(0x90);
            WriteReg(0x90, val & 0x7F);
        } else {
            // 映射计算：将 1~100 映射到 寄存器值 20~28
            // 公式：MinReg + (input * (MaxReg - MinReg) / MaxInput)
            // 20 + (brightness * 8 / 100)
            if (brightness > 100) {
                brightness = 100;
            }
            uint8_t reg_val = 20 + ((uint16_t)brightness * 8 / 100);
            WriteReg(0x99, reg_val);

            // Make sure DLDO1 on
            uint8_t val = ReadReg(0x90);
            if (!(val & 0x80)) {
                WriteReg(0x90, val | 0x80);
            }
        }
    }

    /**
     * @brief Set charge current.
     * @param  opt: See xpowers_axp2101_chg_curr_t enum for details.
     * @retval
     */
    bool setChargerConstantCurr(uint8_t opt)
    {
        if (opt > XPOWERS_AXP2101_CHG_CUR_1000MA) {
            return false;
        }
        int val = ReadReg(XPOWERS_AXP2101_ICC_CHG_SET);
        if (val == -1) {
            return false;
        }
        val &= 0xE0;
        WriteReg(XPOWERS_AXP2101_ICC_CHG_SET, val | opt);
        return true;
    }

    // AXP2101 status1: bit 5 VBUS good, bit 3 battery present.
    // Reg 0x18 bit 1 controls ONLY the main battery charger.
    esp_err_t ApplyChargeProtection(stackchan::charge::Settings settings, int level,
                                    bool& enabled, bool& changed)
    {
        constexpr uint8_t reg = 0x18, mask = 1U << 1;
        uint8_t status_reg = 0x00, status = 0, control = 0;
        // This is called from the existing power polling timer. Bound new
        // I2C operations and never reboot on a transient bus failure.
        auto read = [this](uint8_t address, uint8_t& value) {
            return i2c_master_transmit_receive(i2c_device_, &address, 1, &value, 1, 20);
        };
        auto err = read(status_reg, status);
        if (err != ESP_OK) return err;
        err = read(reg, control);
        if (err != ESP_OK) return err;
        const bool current = (control & mask) != 0;
        enabled = stackchan::charge::Target(settings, current, true,
                   (status & 0x08) != 0, (status & 0x20) != 0, level);
        changed = enabled != current;
        if (!changed) return ESP_OK;
        const uint8_t data[] = {reg, static_cast<uint8_t>(enabled ? control | mask : control & ~mask)};
        err = i2c_master_transmit(i2c_device_, data, sizeof(data), 20);
        if (err != ESP_OK) return err;
        uint8_t confirmed = 0;
        err = read(reg, confirmed);
        if (err != ESP_OK) return err;
        return ((confirmed & mask) != 0) == enabled ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
    }

    esp_err_t TryReadPowerStatus(bool& has_external_power, bool& charging, bool& discharging, bool& present)
    {
        uint8_t status[2]{};
        esp_err_t err        = TryReadRegs(0x00, status, sizeof(status));
        if (err != ESP_OK) {
            return err;
        }

        const uint8_t power_status = status[1];
        const uint8_t current_direction = (power_status & 0b01100000) >> 5;
        if (current_direction == 3) {
            return ESP_ERR_INVALID_RESPONSE;
        }
        // VBUS_GOOD is a hardware indication of accepted external power.
        // Charging is a second conservative veto. A merely idle battery
        // current or old charge-done flag is not proof of USB presence.
        present = (status[0] & 0x08) != 0;
        has_external_power = (status[0] & 0x20) != 0 || current_direction == 1;
        charging           = current_direction == 1;
        discharging        = current_direction == 2;
        return ESP_OK;
    }

    esp_err_t TryReadBatteryLevel(int& level)
    {
        uint8_t battery_level = 0;
        esp_err_t err         = TryReadRegs(0xA4, &battery_level, 1);
        if (err != ESP_OK) {
            return err;
        }
        if (battery_level > 100) {
            return ESP_ERR_INVALID_RESPONSE;
        }

        level = battery_level;
        return ESP_OK;
    }

    bool TryLowBatteryPowerOff()
    {
        uint8_t control = 0;
        if (TryReadRegs(0x10, &control, 1) != ESP_OK) return false;
        // Re-read the hardware status immediately before the irreversible
        // write. Invalid or externally-powered samples can NEVER shut down.
        bool external = false, charging = false, discharging = false, present = false;
        int level = -1;
        if (TryReadBatteryLevel(level) != ESP_OK ||
            TryReadPowerStatus(external, charging, discharging, present) != ESP_OK ||
            !stackchan::low_battery::CanPowerOff({level, true, present, external, charging, discharging}) ||
            !stackchan::low_battery::Ready()) return false;
        const uint8_t data[] = {0x10, static_cast<uint8_t>((control & ~0x02U) | 0x01U)};
        ESP_LOGW(TAG, "[LOW_BATTERY] phase=power_off level=%d", level);
        const auto err = i2c_master_transmit(i2c_device_, data, sizeof(data), 20);
        if (err != ESP_OK)
            ESP_LOGW(TAG, "[LOW_BATTERY] phase=power_off_command_failed error=%s", esp_err_to_name(err));
        return err == ESP_OK;
    }
};

class CustomBacklight : public Backlight {
public:
    CustomBacklight(Pmic* pmic) : pmic_(pmic)
    {
    }

    void SetBrightnessImpl(uint8_t brightness) override
    {
        pmic_->SetBrightness(target_brightness_);
        brightness_ = target_brightness_;
    }

private:
    Pmic* pmic_;
};

class Aw9523 : public I2cDevice {
public:
    // Exanpd IO Init
    Aw9523(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr)
    {
        WriteReg(0x02, 0b00000111);  // P0
        WriteReg(0x03, 0b10001111);  // P1
        WriteReg(0x04, 0b00011000);  // CONFIG_P0
        WriteReg(0x05, 0b00001100);  // CONFIG_P1
        WriteReg(0x11, 0b00010000);  // GCR P0 port is Push-Pull mode.
        WriteReg(0x12, 0b11111111);  // LEDMODE_P0
        WriteReg(0x13, 0b11111111);  // LEDMODE_P1
    }

    void ResetAw88298()
    {
        ESP_LOGI(TAG, "Reset AW88298");
        WriteReg(0x02, 0b00000011);
        vTaskDelay(pdMS_TO_TICKS(10));
        WriteReg(0x02, 0b00000111);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    bool SetSdPower(bool enabled)
    {
        // CoreS3: AW9523 P0.4 is SD_EN. Never alter unrelated expander bits.
        constexpr uint8_t bit = 1U << 4;
        uint8_t state = 0, direction = 0;
        if (TryReadRegs(0x02, &state, 1) != ESP_OK ||
            TryReadRegs(0x04, &direction, 1) != ESP_OK) return false;
        const auto write = [this](uint8_t reg, uint8_t value) {
            const uint8_t data[] = {reg, value};
            return i2c_master_transmit(i2c_device_, data, sizeof(data), 100) == ESP_OK;
        };
        // ALDO4 is already configured to 3.3 V by Pmic. SD_EN is
        // active-high. Drive both states; leaving the disable pin floating
        // does not guarantee that the card has actually powered down.
        const uint8_t next_state = enabled ? (state | bit) : (state & ~bit);
        if (!write(0x02, next_state) || !write(0x04, direction & ~bit)) return false;
        uint8_t actual_state = 0, actual_direction = 0;
        if (TryReadRegs(0x02, &actual_state, 1) != ESP_OK ||
            TryReadRegs(0x04, &actual_direction, 1) != ESP_OK) return false;
        return !(actual_direction & bit) && ((actual_state & bit) == (next_state & bit));
    }

    void ResetIli9342()
    {
        ESP_LOGI(TAG, "Reset IlI9342");
        WriteReg(0x03, 0b10000001);
        vTaskDelay(pdMS_TO_TICKS(20));
        WriteReg(0x03, 0b10000011);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
};

class Ft6336 : public I2cDevice {
public:
    struct ControllerVersion {
        uint8_t cipher  = 0;
        uint8_t firm_id = 0;
        uint8_t vendor  = 0;
    };

    struct TouchPoint_t {
        int num = 0;
        int x   = -1;
        int y   = -1;
    };

    Ft6336(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr)
    {
        read_buffer_ = new uint8_t[6];
    }

    ~Ft6336()
    {
        delete[] read_buffer_;
    }

    bool ReadControllerVersion(ControllerVersion& version)
    {
        constexpr int kMaxAttempts  = 5;
        constexpr int kRetryDelayMs = 20;

        version = {};
        for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const uint8_t work_mode[] = {0x00, 0x00};
            uint8_t info[6]           = {};
            esp_err_t err             = i2c_master_transmit(i2c_device_, work_mode, sizeof(work_mode), 100);
            if (err == ESP_OK) {
                err = TryReadRegs(0xA3, info, sizeof(info));
            }

            if (err == ESP_OK && info[0] != 0 && info[5] != 0) {
                version.cipher  = info[0];
                version.firm_id = info[3];
                version.vendor  = info[5];
                return true;
            }

            if (attempt + 1 < kMaxAttempts) {
                vTaskDelay(pdMS_TO_TICKS(kRetryDelayMs));
            }
        }
        return false;
    }

    bool UpdateTouchPoint()
    {
        auto err = TryReadRegs(0x02, read_buffer_, 6);
        if (err != ESP_OK) {
            tp_.num = 0;
            tp_.x   = -1;
            tp_.y   = -1;

            consecutive_failures_++;
            int64_t now_us = esp_timer_get_time();
            if (last_error_log_us_ == 0 || (now_us - last_error_log_us_) >= 1000 * 1000) {
                ESP_LOGW(TAG, "FT6336 read failed (%s), skipped %lu sample(s)", esp_err_to_name(err),
                         static_cast<unsigned long>(consecutive_failures_));
                last_error_log_us_ = now_us;
            }
            return false;
        }

        consecutive_failures_ = 0;
        tp_.num               = read_buffer_[0] & 0x0F;
        tp_.x                 = ((read_buffer_[1] & 0x0F) << 8) | read_buffer_[2];
        tp_.y                 = ((read_buffer_[3] & 0x0F) << 8) | read_buffer_[4];
        return true;
    }

    inline const TouchPoint_t& GetTouchPoint()
    {
        return tp_;
    }

private:
    uint8_t* read_buffer_ = nullptr;
    TouchPoint_t tp_;
    int64_t last_error_log_us_     = 0;
    uint32_t consecutive_failures_ = 0;
};

class M5StackCoreS3Board : public WifiBoard {
private:
    static constexpr int kPowerStatePollIntervalMs    = 1000;
    static constexpr int kPowerReadErrorLogIntervalMs = 10000;

    struct PowerState {
        bool has_external_power  = false;
        bool charging            = false;
        bool discharging         = false;
        int battery_level        = 0;
        bool status_valid        = false;
        bool battery_level_valid = false;
    };

    i2c_master_bus_handle_t i2c_bus_;
    Pmic* pmic_;
    Aw9523* aw9523_;
    Ft6336* ft6336_;
    LvglDisplay* display_;
    StackChanCamera* camera_;
    StackChanPerception* perception_ = nullptr;
    esp_timer_handle_t touchpad_timer_;
    std::mutex power_state_mutex_;
    std::mutex camera_storage_mutex_;
    PowerState power_state_;
    int64_t last_power_state_check_ms_        = 0;
    int64_t last_power_error_log_ms_          = 0;
    uint32_t consecutive_power_read_failures_ = 0;
    stackchan::low_battery::Detector low_battery_detector_;
    int64_t last_charge_check_ms_ = -30000;
    int last_charge_policy_ = -1;
    bool last_charge_error_ = false;

    void PollChargeProtection(int level)
    {
        namespace charge = stackchan::charge;
        if (!charge::Loaded()) return;
        const auto settings = charge::Get();
        const int packed = charge::Pack(settings);
        const int64_t now_ms = esp_timer_get_time() / 1000;
        if (packed == last_charge_policy_ && now_ms - last_charge_check_ms_ < 30000) return;
        last_charge_policy_ = packed;
        last_charge_check_ms_ = now_ms;
        bool enabled = false, changed = false;
        const auto err = pmic_->ApplyChargeProtection(settings, level, enabled, changed);
        if (err != ESP_OK) {
            charge::ReportApplied(-1);
            if (!last_charge_error_)
                ESP_LOGW(TAG, "Charge protection I2C failed: %s; retry on next check", esp_err_to_name(err));
            last_charge_error_ = true;
            last_charge_check_ms_ = now_ms - 30000;  // retry on the next poll
            return;
        }
        const int previous = charge::Applied();
        charge::ReportApplied(enabled ? 1 : 0);
        if (changed || previous != (enabled ? 1 : 0) || last_charge_error_)
            ESP_LOGI(TAG, "[CHARGE_PROTECTION] charger=%s level=%d low=%d high=%d protection=%d",
                     enabled ? "enabled" : "disabled", level, settings.low, settings.high, settings.enabled);
        last_charge_error_ = false;
    }

    void RefreshPowerState()
    {
        bool has_external_power = false;
        bool charging           = false;
        bool discharging        = false;
        int battery_level       = 0;
        bool battery_present    = false;
        esp_err_t status_err    = pmic_->TryReadPowerStatus(has_external_power, charging, discharging, battery_present);
        esp_err_t level_err     = pmic_->TryReadBatteryLevel(battery_level);
        namespace low = stackchan::low_battery;
        const low::Sample sample{battery_level, status_err == ESP_OK && level_err == ESP_OK,
                                 battery_present, has_external_power, charging, discharging};
        const bool previous = low_battery_detector_.active;
        const bool shutdown = low_battery_detector_.Observe(sample);
        low::Publish(sample, shutdown);
        if (shutdown != previous)
            ESP_LOGI(TAG, "[LOW_BATTERY] phase=%s level=%d external=%d",
                     shutdown ? "detected" : "canceled", battery_level, has_external_power);

        {
            std::lock_guard<std::mutex> lock(power_state_mutex_);
            if (status_err == ESP_OK) {
                power_state_.has_external_power = has_external_power;
                power_state_.charging           = charging;
                power_state_.discharging        = discharging;
                power_state_.status_valid       = true;
            } else {
                power_state_.status_valid = false;
            }
            if (level_err == ESP_OK) {
                power_state_.battery_level       = battery_level;
                power_state_.battery_level_valid = true;
            } else {
                power_state_.battery_level_valid = false;
            }
        }

        if (status_err != ESP_OK || level_err != ESP_OK) {
            consecutive_power_read_failures_++;
            const int64_t now_ms = esp_timer_get_time() / 1000;
            if (last_power_error_log_ms_ == 0 || (now_ms - last_power_error_log_ms_) >= kPowerReadErrorLogIntervalMs) {
                ESP_LOGW(TAG, "AXP2101 read failed: status=%s, level=%s; keeping previous values (%lu failure(s))",
                         esp_err_to_name(status_err), esp_err_to_name(level_err),
                         static_cast<unsigned long>(consecutive_power_read_failures_));
                last_power_error_log_ms_ = now_ms;
            }
            return;
        }

        if (consecutive_power_read_failures_ != 0) {
            ESP_LOGI(TAG, "AXP2101 reads recovered after %lu failure(s)",
                     static_cast<unsigned long>(consecutive_power_read_failures_));
            consecutive_power_read_failures_ = 0;
            last_power_error_log_ms_         = 0;
        }
        PollChargeProtection(battery_level);
        if (low::Ready() && low::CanPowerOff(sample)) {
            // Existing SD transaction mutex covers FAT close and unmount.
            // Never block the power timer on an active card operation.
            stackchan::sd::TryWhenIdle([](void* ctx) {
                return static_cast<Pmic*>(ctx)->TryLowBatteryPowerOff();
            }, pmic_);
        }
    }

    void PollPowerState()
    {
        const int64_t now_ms = esp_timer_get_time() / 1000;
        if (last_power_state_check_ms_ != 0 && (now_ms - last_power_state_check_ms_) < kPowerStatePollIntervalMs) {
            return;
        }
        last_power_state_check_ms_ = now_ms;
        RefreshPowerState();
    }

    void InitializeI2c()
    {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port          = (i2c_port_t)1,
            .sda_io_num        = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num        = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source        = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority     = 0,
            .trans_queue_depth = 0,
            .flags =
                {
                    .enable_internal_pullup = 1,
                },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void I2cDetect()
    {
        uint8_t address;
        printf("     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\r\n");
        for (int i = 0; i < 128; i += 16) {
            printf("%02x: ", i);
            for (int j = 0; j < 16; j++) {
                fflush(stdout);
                address       = i + j;
                esp_err_t ret = i2c_master_probe(i2c_bus_, address, pdMS_TO_TICKS(200));
                if (ret == ESP_OK) {
                    printf("%02x ", address);
                } else if (ret == ESP_ERR_TIMEOUT) {
                    printf("UU ");
                } else {
                    printf("-- ");
                }
            }
            printf("\r\n");
        }
    }

    void InitializeAxp2101()
    {
        ESP_LOGI(TAG, "Init AXP2101");
        pmic_ = new Pmic(i2c_bus_, 0x34);
    }

    void InitializeAw9523()
    {
        ESP_LOGI(TAG, "Init AW9523");
        aw9523_ = new Aw9523(i2c_bus_, 0x58);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    void PollTouchpad()
    {
        if (!ft6336_->UpdateTouchPoint()) {
            return;
        }
        auto& touch_point = ft6336_->GetTouchPoint();

        // Update hal touch point
        hal_bridge::set_touch_point(touch_point.num, touch_point.x, touch_point.y);
    }

    void InitializeFt6336()
    {
        ESP_LOGI(TAG, "Init FT6336");
        ft6336_ = new Ft6336(i2c_bus_, 0x38);
    }

    void StartTouchpadTimer()
    {
        // 创建定时器，20ms 间隔
        esp_timer_create_args_t timer_args = {
            .callback =
                [](void* arg) {
                    M5StackCoreS3Board* board = (M5StackCoreS3Board*)arg;
                    board->PollTouchpad();
                    board->PollPowerState();
                },
            .arg                   = this,
            .dispatch_method       = ESP_TIMER_TASK,
            .name                  = "touchpad_timer",
            .skip_unhandled_events = true,
        };

        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &touchpad_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(touchpad_timer_, 20 * 1000));
    }

    void InitializeSpi()
    {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num      = SD_SPI_MOSI_GPIO;
        buscfg.miso_io_num      = SD_SPI_MISO_GPIO;  // LCD DC is switched by CoreS3 SD library
        buscfg.sclk_io_num      = SD_SPI_CLK_GPIO;
        buscfg.quadwp_io_num    = GPIO_NUM_NC;
        buscfg.quadhd_io_num    = GPIO_NUM_NC;
        buscfg.max_transfer_sz  = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeIli9342Display()
    {
        ESP_LOGI(TAG, "Init IlI9342");

        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel       = nullptr;

        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num                   = GPIO_NUM_3;
        io_config.dc_gpio_num                   = SD_SPI_MISO_GPIO;
        io_config.spi_mode                      = 2;
        io_config.pclk_hz                       = 40 * 1000 * 1000;
        io_config.trans_queue_depth             = 10;
        io_config.lcd_cmd_bits                  = 8;
        io_config.lcd_param_bits                = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num             = GPIO_NUM_NC;
        panel_config.rgb_ele_order              = LCD_RGB_ELEMENT_ORDER_BGR;
        panel_config.bits_per_pixel             = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));

        esp_lcd_panel_reset(panel);
        aw9523_->ResetIli9342();

        esp_lcd_panel_init(panel);

        Ft6336::ControllerVersion touch_version;
        const bool touch_version_valid = ft6336_->ReadControllerVersion(touch_version);
        const bool is_ili9342e = touch_version_valid && touch_version.firm_id == 0x12 && touch_version.vendor == 0x11;
        if (touch_version_valid) {
            ESP_LOGI(TAG, "CIPHER:0x%02X / FIRMID:0x%02X / VENDID:0x%02X, panel:%s", touch_version.cipher,
                     touch_version.firm_id, touch_version.vendor, is_ili9342e ? "ILI9342E" : "ILI9342C");
        } else {
            ESP_LOGW(TAG, "FT6336 version read failed, panel:ILI9342C");
        }

        if (is_ili9342e) {
            ESP_LOGI(TAG, "Apply ILI9342E panel initialization");
            ESP_ERROR_CHECK(ApplyIli9342eInit(panel_io));
        }

        esp_lcd_panel_invert_color(panel, true);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        // display_ = new StackChanLcdDisplay(panel_io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X,
        //                                    DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
        display_ = new StackChanAvatarDisplay(panel_io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X,
                                              DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeCamera()
    {
        ESP_LOGI(TAG, "Init Camera");

        static esp_cam_ctlr_dvp_pin_config_t dvp_pin_config = {
            .data_width = CAM_CTLR_DATA_WIDTH_8,
            .data_io =
                {
                    [0] = CAMERA_PIN_D0,
                    [1] = CAMERA_PIN_D1,
                    [2] = CAMERA_PIN_D2,
                    [3] = CAMERA_PIN_D3,
                    [4] = CAMERA_PIN_D4,
                    [5] = CAMERA_PIN_D5,
                    [6] = CAMERA_PIN_D6,
                    [7] = CAMERA_PIN_D7,
                },
            .vsync_io = CAMERA_PIN_VSYNC,
            .de_io    = CAMERA_PIN_HREF,
            .pclk_io  = CAMERA_PIN_PCLK,
            .xclk_io  = CAMERA_PIN_XCLK,
        };

        esp_video_init_sccb_config_t sccb_config = {
            .init_sccb  = false,
            .i2c_handle = i2c_bus_,
            .freq       = 100000,
        };

        esp_video_init_dvp_config_t dvp_config = {
            .sccb_config = sccb_config,
            .reset_pin   = CAMERA_PIN_RESET,
            .pwdn_pin    = CAMERA_PIN_PWDN,
            .dvp_pin     = dvp_pin_config,
            .xclk_freq   = XCLK_FREQ_HZ,
        };

        esp_video_init_config_t video_config = {
            .dvp = &dvp_config,
        };

        camera_ = new StackChanCamera(video_config, stackchan::stage1::sensors::BeforeCameraBuffers, 1000, true);
        camera_->SetStorageMutex(&camera_storage_mutex_);
        camera_->SetHMirror(false);
    }

public:
    M5StackCoreS3Board()
    {
        InitializeI2c();
        InitializeAxp2101();
        InitializeAw9523();
        I2cDetect();
        InitializeFt6336();
        InitializeSpi();
        InitializeIli9342Display();
        // Register only: SD is never mounted during board initialization.
        stackchan::sd::Configure({
            .display_io = static_cast<StackChanAvatarDisplay*>(display_)->GetPanelIOForSd(),
            .camera_mutex = &camera_storage_mutex_,
            .power_context = aw9523_,
            .set_power = [](void* ctx, bool on) {
                return static_cast<Aw9523*>(ctx)->SetSdPower(on);
            },
        });
        InitializeCamera();
#if CONFIG_STACKCHAN_PERCEPTION_ENABLED
        perception_ = new StackChanPerception(camera_, static_cast<StackChanAvatarDisplay*>(display_));
#endif
        stackchan::charge::Load();
        StartTouchpadTimer();
        GetBacklight()->RestoreBrightness();
    }

    // Return to the launcher-owned local configuration AP without running
    // the AI application or creating another Wi-Fi manager.
    void StartWifiConfigMode() override
    {
        ESP_LOGW(TAG, "WiFi setup required; opening local configuration AP");
        GetHAL().requestAppSetup();
    }

    virtual AudioCodec* GetAudioCodec() override
    {
        static CoreS3AudioCodec audio_codec(i2c_bus_, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
                                            AUDIO_I2S_GPIO_MCLK, AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS,
                                            AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN, AUDIO_CODEC_AW88298_ADDR,
                                            AUDIO_CODEC_ES7210_ADDR, AUDIO_INPUT_REFERENCE, 60.0f);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override
    {
        return display_;
    }

    virtual Camera* GetCamera() override
    {
        return camera_;
    }

    void OnAudioInputFrame(const int16_t* samples, size_t frames, size_t channels, size_t microphone_channels) override
    {
        if (perception_) perception_->OnAudioInputFrame(samples, frames, channels, microphone_channels);
    }

    void OnWakeWordDetected() override
    {
        if (perception_) perception_->OnWakeWordDetected();
    }

    void OnConversationEnded() override
    {
        if (perception_) perception_->OnConversationEnded();
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override
    {
        std::lock_guard<std::mutex> lock(power_state_mutex_);
        if (!power_state_.status_valid || !power_state_.battery_level_valid) {
            return false;
        }

        level       = power_state_.battery_level;
        charging    = power_state_.charging;
        discharging = power_state_.discharging;
        return true;
    }

    virtual Backlight* GetBacklight() override
    {
        static CustomBacklight backlight(pmic_);
        return &backlight;
    }

    i2c_master_bus_handle_t GetI2cBus()
    {
        return i2c_bus_;
    }
};

DECLARE_BOARD(M5StackCoreS3Board);

i2c_master_bus_handle_t hal_bridge::board_get_i2c_bus()
{
    auto& board = (M5StackCoreS3Board&)Board::GetInstance();
    return board.GetI2cBus();
}

StackChanCamera* hal_bridge::board_get_camera()
{
    auto& board = Board::GetInstance();
    auto camera = (StackChanCamera*)board.GetCamera();
    return camera;
}

int hal_bridge::board_get_battery_level()
{
    auto& board      = Board::GetInstance();
    int level        = 0;
    bool charging    = false;
    bool discharging = false;
    if (board.GetBatteryLevel(level, charging, discharging)) {
        return level;
    } else {
        return 100;
    }
}

bool hal_bridge::board_is_battery_charging()
{
    auto& board      = Board::GetInstance();
    int level        = 0;
    bool charging    = false;
    bool discharging = false;
    if (board.GetBatteryLevel(level, charging, discharging)) {
        return charging;
    } else {
        return false;
    }
}

void hal_bridge::board_set_backlight_brightness(uint8_t brightness, bool permanent)
{
    auto& board    = Board::GetInstance();
    auto backlight = board.GetBacklight();
    if (backlight) {
        backlight->SetBrightness(brightness, false);
        if (permanent) {
            Settings settings("display", true);
            settings.SetInt("brightness", brightness);
        }
    }
}

uint8_t hal_bridge::board_get_backlight_brightness()
{
    auto& board    = Board::GetInstance();
    auto backlight = board.GetBacklight();
    if (backlight) {
        return backlight->brightness();
    } else {
        return 0;
    }
}

void hal_bridge::board_set_speaker_volume(uint8_t volume, bool permanent)
{
    auto& board      = Board::GetInstance();
    auto audio_codec = board.GetAudioCodec();
    if (audio_codec) {
        Settings settings("audio", false);
        const int persisted_volume = settings.GetInt("output_volume", audio_codec->output_volume());
        audio_codec->SetOutputVolume(volume);
        if (!permanent) {
            Settings writable_settings("audio", true);
            writable_settings.SetInt("output_volume", persisted_volume);
            return;
        }
    }
}

uint8_t hal_bridge::board_get_speaker_volume()
{
    int volume = 70;
    Settings settings("audio", false);
    volume = settings.GetInt("output_volume", volume);
    if (volume < 0) {
        volume = 0;
    } else if (volume > 100) {
        volume = 100;
    }
    return static_cast<uint8_t>(volume);
}

void hal_bridge::toggle_xiaozhi_chat_state()
{
    auto& app = Application::GetInstance();
    if (app.GetDeviceState() == kDeviceStateStarting) {
        // EnterWifiConfigMode();
        return;
    }
    app.ToggleChatState();
}
