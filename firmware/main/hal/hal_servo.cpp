/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include "drivers/FTServo_Arduino/src/SCSCL.h"
#include <stackchan/stackchan.h>
#include <stackchan/motion/servo_executor.h>
#include <stackchan/motion/measured_pose_history.h>
#include <esp_heap_caps.h>
#include <memory>
#include <new>
#include <smooth_ui_toolkit.hpp>
#include <mooncake_log.h>
#include <settings.h>
#include <mutex>
#include <cstdlib>
#include <array>

using namespace smooth_ui_toolkit;
using namespace stackchan::motion;

static SCSCL _scs_bus;
static std::mutex _scs_bus_mutex;

struct ServoConfig_t {
    int id             = -1;
    int defaultZeroPos = 0;
    Vector2i angleLimit;
    Vector2i rawPosLimit;
    std::string settingNs;
    std::string settingZeroPositionKey;
    bool enablePwmMode = false;
    bool enableStallProtection = false;
};

class ScsServo : public Servo {
public:
    static inline const std::string _tag = "ScsServo";

    ScsServo(const ServoConfig_t& config) : _config(config), _runtime_raw_pos_limit(config.rawPosLimit)
    {
    }

    void init() override
    {
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        // Small optional history in PSRAM: do not consume the scarce DMA heap.
        if (!pose_history_) {
            void* storage=heap_caps_malloc(sizeof(MeasuredPoseHistory),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
            if (storage) pose_history_.reset(new(storage) MeasuredPoseHistory{});
            else ESP_LOGW("ScsServo","[TRACK_POSE] history unavailable id=%d",_config.id);
        }
        reset_runtime_limits();
        set_angle_limit(_config.angleLimit);
        get_zero_pos_from_nvs();
        Servo::init();
    }

    void get_zero_pos_from_nvs()
    {
        _zero_pos     = _config.defaultZeroPos;
        bool is_valid = false;

        {
            Settings settings(_config.settingNs, false);
            int nvs_zero_pos = settings.GetInt(_config.settingZeroPositionKey, -1);

            // Limit check
            if (nvs_zero_pos >= _config.rawPosLimit.x && nvs_zero_pos <= _config.rawPosLimit.y) {
                _zero_pos = nvs_zero_pos;
                is_valid  = true;
                mclog::tagInfo(_tag, "id: {} get zero pos: {} from settings", _config.id, _zero_pos);
            } else {
                is_valid = false;
                mclog::tagWarn(_tag, "id: {} get invalid zero pos: {} from settings", _config.id, nvs_zero_pos);
            }
        }

        if (!is_valid) {
            _zero_pos = _config.defaultZeroPos;
            mclog::tagInfo(_tag, "id: {} override zero pos to default: {}", _config.id, _zero_pos);

            Settings settings(_config.settingNs, true);
            settings.SetInt(_config.settingZeroPositionKey, _zero_pos);
        }
    }

    void update() override
    {
        if (executor::external()) {
            executor::invoke([&] { update(); });
            return;
        }
        {
            std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
            if (_communication_quarantined) {
                std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
                recover_communication_locked(GetHAL().millis());
            }
        }
        Servo::update();
        // Continue monitoring the last physical setpoint even when the
        // interpolation has finished or its quantized position is unchanged.
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        {
            std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
            if (_config.enableStallProtection && _torque_commanded_enabled &&
                _current_mode == Mode::Position && _monitor_target >= 0) {
                update_stall_protection(_monitor_target);
            }
        }
        report_bus_stats();
    }

    int _sweep_hold_raw = -1;
    int _sweep_target_raw = -1;
    int _sweep_rate = 0;
    uint32_t _sweep_sent_tick = 0, _sweep_check_tick = 0;
    bool _sweep_accepted = false;
    bool _sweep_hold_accepted = false;
    unsigned _sweep_retries = 0;
    bool supports_hardware_sweep() const override { return true; }
    int angle_to_raw(int angle) const {
        return uitk::clamp(_zero_pos + angle * 16 / 5 / 10,
                           _runtime_raw_pos_limit.x, _runtime_raw_pos_limit.y);
    }
    bool send_position(int raw, uint16_t duration)
    {
        const auto before = _scs_bus.getWriteAckDiagnostic(_config.id).received;
        const bool transmitted = _scs_bus.WritePos(_config.id, raw, duration, 0) == 1;
        _feedback_position = -1;
        _last_tracking_raw = -1;
        _last_ack_raw = -1;
        observe_protocol(_command_identity, raw);
        if (transmitted) remember_target(raw, _command_identity);
        else fault(FaultOp::Write, _command_identity, raw, kTxFailed);
        return transmitted && _scs_bus.getWriteAckDiagnostic(_config.id).received != before && _scs_bus.getState() == 0;
    }
    bool issue_sweep(int raw, int rate, int start)
    {
        const int duration = uitk::clamp((std::abs(raw - start) * 3125 + rate - 1) / rate, 20, 9999);
        _sweep_sent_tick = GetHAL().millis();
        return send_position(raw, duration);
    }
    bool write_hardware_sweep(int angle, int rate, int measured) override
    {
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::unique_lock<std::mutex> bus_lock(_scs_bus_mutex);
        _sweep_hold_raw = -1;
        _sweep_hold_accepted = false;
        _sweep_stop_waiting = false;
        _sweep_target_raw = angle_to_raw(angle);
        _sweep_rate = uitk::clamp(rate, 1, 1000);
        _sweep_retries = 0;
        check_mode(Mode::Position);
        const int start = angle_to_raw(measured);
        if (sweep_cancelled()) { requestHardwareStop("detection_or_end"); return false; }
        _sweep_accepted = issue_sweep(_sweep_target_raw, _sweep_rate, start);
        _sweep_check_tick = _sweep_sent_tick;
        const bool ack = _sweep_accepted;
        bus_lock.unlock();
        ESP_LOGI("ScsServo", "[SWEEP_START] id=%d rev=%u measured=%d target=%d raw=%d rate=%d ack=%d",
                 _config.id, getCommandRevision(), measured, angle, _sweep_target_raw, rate, ack);
        return ack;
    }

    void service_hardware_sweep() override
    {
        if (_sweep_accepted || GetHAL().millis() - _sweep_check_tick < 100) return;
        _sweep_check_tick = GetHAL().millis();
        std::unique_lock<std::mutex> bus_lock(_scs_bus_mutex);
        const int goal = _scs_bus.readWord(_config.id, SCSCL_GOAL_POSITION_L);
        observe_protocol(feedback_identity(), _monitor_target);
        if (goal < 0) fault(FaultOp::State, feedback_identity(), _monitor_target, _scs_bus.getLastError());
        if (goal == _sweep_target_raw) _sweep_accepted = true;
        // A missing read is not a rejected command. Retry only a confirmed
        // mismatch, using a new measured starting point and a bounded count.
        else if (goal >= 0 && _sweep_retries < 2) {
            uint8_t error = 0;
            const int raw = read_position_with_retry(error, feedback_identity(), _monitor_target);
            if (is_raw_pos_valid(raw) && !_hardware_stop_requested.load() && !sweep_cancelled()) {
                ++_sweep_retries;
                _sweep_accepted = issue_sweep(_sweep_target_raw, _sweep_rate, raw);
            }
        }
        const bool accepted = _sweep_accepted;
        const unsigned retries = _sweep_retries;
        bus_lock.unlock();
        ESP_LOGI("ScsServo", "[SWEEP_ACCEPT] id=%d goal=%d accepted=%d retries=%u", _config.id, goal, accepted, retries);
        if (!_sweep_accepted && ((retries >= 2 && goal >= 0) || GetHAL().millis() - _sweep_sent_tick > 8000)) requestHardwareStop("command_unconfirmed");
    }

    bool hold_hardware_sweep(int& measured) override
    {
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::unique_lock<std::mutex> bus_lock(_scs_bus_mutex);
        const uint32_t started = GetHAL().millis();
        if (!_sweep_stop_waiting) {
            _sweep_stop_waiting = true;
            _sweep_stop_since = started;
        } else if (started - _sweep_stop_since >= 3000) {
            quarantine_locked("sweep_stop_unconfirmed");
            return false; // revision retired; never pretend that the hold was verified
        }
        bool ack = false;
        uint8_t error = 0;
        if (_sweep_hold_raw < 0) {
            // A sample from this instant is preferred. Do not stop at a stale
            // interpolated position or repeatedly move the hold target.
            int raw = read_position_with_retry(error, feedback_identity(), _monitor_target);
            if (!is_raw_pos_valid(raw)) return false;
            _sweep_hold_raw = raw;
            ack = send_position(raw, 20);
            _sweep_hold_accepted = ack;
            _sweep_check_tick = GetHAL().millis();
            bus_lock.unlock();
            ESP_LOGI("ScsServo", "[SWEEP_HOLD_SENT] id=%d rev=%u raw=%d ack=%d reason=%s elapsed_ms=%u",
                     _config.id, getCommandRevision(), raw, ack, _hardware_stop_reason.load(),
                     static_cast<unsigned>(GetHAL().millis()-started));
            return false;
        }
        if (GetHAL().millis() - _sweep_check_tick < 40) return false;
        _sweep_check_tick = GetHAL().millis();
        const int actual = read_position_with_retry(error, feedback_identity(), _monitor_target);
        if (!is_raw_pos_valid(actual)) return false;
        const int moving = _scs_bus.ReadMove(_config.id);
        observe_protocol(feedback_identity(), _monitor_target);
        if (moving < 0) fault(FaultOp::State, feedback_identity(), _monitor_target, _scs_bus.getLastError());
        // Actual stopped feedback is sufficient if it matches the hold.
        // Never interpret a missing register read as a mismatched target.
        int goal = -1;
        if (!_sweep_hold_accepted || (moving == 0 && std::abs(actual - _sweep_hold_raw) > 2)) {
            goal = _scs_bus.readWord(_config.id, SCSCL_GOAL_POSITION_L);
            observe_protocol(feedback_identity(), _monitor_target);
            if (goal < 0) fault(FaultOp::State, feedback_identity(), _monitor_target, _scs_bus.getLastError());
            if (goal == _sweep_hold_raw) _sweep_hold_accepted = true;
        }
        const bool verified = _sweep_hold_accepted && moving == 0 && std::abs(actual - _sweep_hold_raw) <= 2;
        if (!verified && moving >= 0) {
            if (goal >= 0 && goal != _sweep_hold_raw) {
                // Rejected hold: sample a new current position, not an old
                // position that would pull the moving actuator backwards.
                _sweep_hold_raw = -1;
                _sweep_hold_accepted = false;
            } else if (_sweep_hold_accepted && moving == 0) {
                // Actuator reports stopped at a small offset. Preserve the
                // measured pose rather than repeatedly hunting the hold.
                measured = raw_pos_to_angle(actual);
                _sweep_hold_raw = -1;
                bus_lock.unlock();
                ESP_LOGI("ScsServo", "[SWEEP_STOP] id=%d measured=%d verified=1 settled_offset=1", _config.id, measured);
                return true;
            }
        }
        measured = raw_pos_to_angle(actual);
        if (verified) _sweep_hold_raw = -1;
        bus_lock.unlock();
        ESP_LOGI("ScsServo", "[SWEEP_STOP] id=%d actual_raw=%d goal_raw=%d moving=%d verified=%d elapsed_ms=%u",
                 _config.id, actual, goal, moving, verified, static_cast<unsigned>(GetHAL().millis()-started));
        return verified;
    }

    void set_angle_impl(int angle) override
    {
        writeAngle(angle, 0);
    }

    void set_tracking_angle_impl(int angle, int rate) override
    {
        writeAngle(angle, rate);
    }

    // The measured pose, rather than the last estimated setpoint, anchors
    // the first segment after a delayed control cycle or fresh tracking entry.
    void reanchor_tracking_impl(int measured) override
    {
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        _last_tracking_raw = angle_to_raw(measured);
        _last_ack_raw = -1;
    }

    void writeAngle(int angle, int rate)
    {
        if (executor::external()) {
            executor::invoke([&] { writeAngle(angle, rate); });
            return;
        }
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
        if (_communication_quarantined) return;
        const int mapped_angle = angle_to_raw(angle);

        // mclog::tagInfo(_tag, "id: {} mapped angle: {}", _id, mapped_angle);

        // Protect the previously issued physical target, not a new
        // interpolation point which has not been sent to the actuator.
        if (_monitor_target >= 0 && update_stall_protection(_monitor_target)) {
            return;
        }

        check_mode(Mode::Position);
        // Keep the existing tracking rate calculation and duplicate suppression.
        // Ordinary animation can repeat the same quantized position. Only skip
        // an acknowledged identical command within the same motion revision.
        const uint32_t revision = getCommandRevision();
        const uint32_t now = GetHAL().millis();
        const bool duplicate = _last_ack_raw == mapped_angle && _last_ack_rate == rate &&
                               (rate > 0 || _last_ack_revision == revision) &&
                               now - _last_ack_tick < kNormalRefreshMs;
        if (duplicate) {
            return;
        }
        uint16_t duration = 20;
        if (rate > 0 && _last_tracking_raw >= 0) {
            // SCS0009 position quantum is 0.3125 degrees. Time is ms.
            // Rounded up so the requested segment does not exceed the rate.
            const int delta = std::abs(mapped_angle - _last_tracking_raw);
            const int ms = (delta * 3125 + rate - 1) / rate;
            duration = static_cast<uint16_t>(uitk::clamp(ms, 20, 65535));
        }
        const auto ack_before = _scs_bus.getWriteAckDiagnostic(_config.id).received;
        // Give streaming position writes a short margin for UART delivery under load.
        constexpr uint16_t kPositionAckTimeoutUs = 1500;
        const bool transmitted = _scs_bus.WritePos(_config.id, mapped_angle, duration, 0, kPositionAckTimeoutUs) == 1;
        if (!_feedback_bulk) _feedback_position = -1;
        observe_protocol(_command_identity, mapped_angle);
        if (!transmitted) {
            // Do not advance the physical command baseline on a failed TX.
            _last_ack_raw = -1;
            fault(FaultOp::Write, _command_identity, mapped_angle, kTxFailed);
            return;
        }
        remember_target(mapped_angle, _command_identity);
        const bool acknowledged = _scs_bus.getWriteAckDiagnostic(_config.id).received != ack_before &&
                                  _scs_bus.getState() == 0;
        _last_tracking_raw = rate > 0 ? mapped_angle : -1;
        _last_ack_raw = acknowledged ? mapped_angle : -1;
        _last_ack_rate = rate;
        _last_ack_revision = revision;
        _last_ack_tick = GetHAL().millis();
    }

    int getCurrentAngle() override
    {
        if (executor::external()) {
            int result{};
            executor::invoke([&] { result = getCurrentAngle(); });
            return result;
        }
        int angle = 0;
        if (tryGetCurrentAngle(angle)) return angle;
        std::lock_guard<std::recursive_mutex> lock(_state_mutex);
        const int fallback = _profile == Profile::HardwareSweep && is_raw_pos_valid(_last_valid_position)
            ? raw_pos_to_angle(_last_valid_position) : Servo::getCurrentAngle();
        return uitk::clamp(fallback, getAngleLimit().x, getAngleLimit().y);
    }

    bool tryGetCurrentAngle(int& angle) override
    {
        if (executor::external()) {
            bool result{};
            executor::invoke([&] { result = tryGetCurrentAngle(angle); });
            return result;
        }
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::unique_lock<std::mutex> bus_lock(_scs_bus_mutex);
        if (_communication_quarantined) return false;
        uint8_t communication_error = 0;
        int current_pos = -1;
        // Both short reads and bulk feedback populate the same measured cache.
        // Limit reuse to 10 ms for short reads, and 50 ms for bulk feedback.
        // Do not reuse the same bulk sample indefinitely across control ticks.
        const uint32_t max_feedback_age = _feedback_bulk ? kStallFeedbackIntervalMs : 10;
        if (is_raw_pos_valid(_feedback_position) &&
            GetHAL().millis() - _feedback_tick <= max_feedback_age) {
            current_pos = _feedback_position;
        } else {
            current_pos = read_position_with_retry(communication_error, feedback_identity(), _monitor_target);
        }
        if (!is_raw_pos_valid(current_pos)) _feedback_position = -1;
        bus_lock.unlock();
        if (!is_raw_pos_valid(current_pos)) {
            return false;
        }

        angle = raw_pos_to_angle(current_pos);
        angle     = uitk::clamp(angle, getAngleLimit().x, getAngleLimit().y);
        // mclog::tagInfo(_tag, "id: {} current pos: {} angle: {}", _id, current_pos, angle);
        return true;
    }

    bool tryGetAngleAt(uint32_t at, int& angle) override
    {
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        if (!pose_history_ || !pose_history_->At(at,angle)) return false;
        angle=uitk::clamp(angle,getAngleLimit().x,getAngleLimit().y);
        return true;
    }

    bool is_moving_impl() override
    {
        if (executor::external()) {
            bool result{};
            executor::invoke([&] { result = is_moving_impl(); });
            return result;
        }
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
        int moving = _scs_bus.ReadMove(_config.id);
        observe_protocol(feedback_identity(), _monitor_target);
        if (moving < 0) {
            fault(FaultOp::State, feedback_identity(), _monitor_target, _scs_bus.getLastError());
            const uint32_t now = GetHAL().millis();
            if (!_move_read_failed) { _move_read_failed = true; _move_read_since = now; }
            else if (now - _move_read_since >= 1000) quarantine_locked("movement_status_timeout");
            return true;
        }
        _move_read_failed = false;
        return moving != 0;
    }

    void setTorqueEnabled(bool enabled) override
    {
        if (executor::external()) {
            executor::invoke([&] { setTorqueEnabled(enabled); });
            return;
        }
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::unique_lock<std::mutex> bus_lock(_scs_bus_mutex);
        // Write ACK is optional and collected by the bus with a short timeout.
        if (_communication_quarantined) return; // recovery owns torque-off retries
        if (_torque_command_known && _torque_commanded_enabled == enabled) return;
        if (!enabled && _profile == Profile::HardwareSweep) {
            // The hardware sweep owns a long target: retire it on torque release.
            uint8_t error = 0;
            const int raw = read_position_with_retry(error, feedback_identity(), _monitor_target);
            if (is_raw_pos_valid(raw)) {
                const auto receipt = feedback_identity();
                if (_scs_bus.WritePos(_config.id, raw, 20, 0) != 1)
                    fault(FaultOp::Write, receipt, raw, kTxFailed);
                observe_protocol(receipt, raw);
                stop_motion_at_angle(raw_pos_to_angle(raw));
            } else {
                stop_motion_at_angle(Servo::getCurrentAngle());
            }
            _sweep_hold_raw = -1;
        }
        _move_read_failed = false;
        _feedback_position = -1;
        _last_tracking_raw = -1;
        _last_ack_raw = -1;
        const auto receipt = enabled ? (_enabling_for_command ? _command_identity : CommandIdentity{}) : feedback_identity();
        const bool torque_sent = _scs_bus.EnableTorque(_config.id, enabled ? 1 : 0) == 1;
        if (!torque_sent)
            fault(FaultOp::Write, receipt, -1, kTxFailed);
        observe_protocol(receipt, -1);
        if (!enabled) { _monitor_target = -1; _physical_identity = {}; reset_stall_detection(); }
        // Only cache the commanded state once the write actually went out;
        // a failed TX must be retried by the next call, not remembered.
        _torque_command_known = torque_sent;
        if (torque_sent) Servo::setTorqueEnabled(enabled);
        bus_lock.unlock();
    }

    bool getTorqueEnabled() override
    {
        if (executor::external()) {
            bool result{};
            executor::invoke([&] { result = getTorqueEnabled(); });
            return result;
        }
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
        int torque_enable = _scs_bus.ReadToqueEnable(_config.id);
        observe_protocol({}, -1);
        if (torque_enable < 0) fault(FaultOp::State, {}, -1, _scs_bus.getLastError());
        // mclog::tagInfo(_tag, "id: {} torque enable: {}", _id, torque_enable);
        return torque_enable > 0;
    }

    void setCurrentAngleAsZero() override
    {
        // NVS writes remain on the caller's internal-stack context.
        std::lock_guard<std::mutex> calibration_lock(_calibration_mutex);
        int saved = -1;
        executor::invoke([&] {
            std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
            std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
            uint8_t communication_error = 0;
            const int current_pos = read_position_with_retry(communication_error);
            if (!is_raw_pos_valid(current_pos)) {
                mclog::tagWarn(_tag, "id: {} ignore invalid zero calibration pos: {}, error: {}",
                               _config.id, current_pos, communication_error_name(communication_error));
                return;
            }
            _zero_pos = current_pos;
            reset_runtime_limits();
            saved = _zero_pos;
        });
        if (saved < 0) return;
        Settings settings(_config.settingNs, true);
        settings.SetInt(_config.settingZeroPositionKey, saved);
        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, saved);
    }

    void resetZeroCalibration() override
    {
        std::lock_guard<std::mutex> calibration_lock(_calibration_mutex);
        executor::invoke([&] {
            std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
            _zero_pos = _config.defaultZeroPos;
            reset_runtime_limits();
        });
        Settings settings(_config.settingNs, true);
        settings.SetInt(_config.settingZeroPositionKey, _config.defaultZeroPos);
        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _config.defaultZeroPos);
    }

    void rotate(int velocity) override
    {
        if (executor::external()) {
            executor::invoke([&] { rotate(velocity); });
            return;
        }
        std::lock_guard<std::recursive_mutex> state_lock(_state_mutex);
        std::unique_lock<std::mutex> bus_lock(_scs_bus_mutex);
        if (_communication_quarantined) return;
        velocity = uitk::clamp(velocity, -1000, 1000);

        if (!_config.enablePwmMode) {
            return;
        }

        int mapped_velocity = map_range(velocity, 0, 1000, 0, 1023);

        // A manual PWM command supersedes a native position sweep. Retire
        // its profile and hold state before changing the actuator mode.
        if (_profile == Profile::HardwareSweep) {
            uint8_t error = 0;
            const int raw = read_position_with_retry(error);
            stop_motion_at_angle(is_raw_pos_valid(raw) ? raw_pos_to_angle(raw) : Servo::getCurrentAngle());
            _sweep_hold_raw = -1;
        }
        check_mode(Mode::PWM);
        _physical_identity = {}; // PWM is not a managed position command.
        if (_scs_bus.WritePWM(_config.id, mapped_velocity) != 1)
            fault(FaultOp::Write, {}, -1, kTxFailed);
        observe_protocol({}, -1);
        bus_lock.unlock();
    }

private:
    enum class Mode { Position = 0, PWM = 1 };

    ServoConfig_t _config;
    std::mutex _calibration_mutex;
    Vector2i _runtime_raw_pos_limit;
    int _zero_pos      = 0;
    Mode _current_mode = Mode::Position;
    bool _torque_command_known = false;
    bool _communication_quarantined = false, _move_read_failed = false, _sweep_stop_waiting = false;
    uint32_t _move_read_since = 0, _sweep_stop_since = 0, _recovery_at = 0;
    CommandIdentity _quarantine_identity{};
    bool motion_admitted() const override { return !_communication_quarantined; }
    // Both state and bus locks are held. Revoke the old revision separately
    // from physical recovery; no new target can be sent in this state.
    void quarantine_locked(const char* reason) {
        if (_communication_quarantined) return;
        _quarantine_identity = feedback_identity();
        _communication_quarantined = true;
        _recovery_at = GetHAL().millis();
        ESP_LOGW("ScsServo", "[SERVO_FAULT] event_id=%lu type=%u rev=%lu id=%d reason=%s quarantine=1",
                 static_cast<unsigned long>(_quarantine_identity.event.generation),
                 static_cast<unsigned>(_quarantine_identity.event.type),
                 static_cast<unsigned long>(_quarantine_identity.revision), _config.id, reason);
        stop_motion_at_angle(Servo::getCurrentAngle());
        _sweep_hold_raw = -1;
        _monitor_target = -1;
        _feedback_position = -1;
        _last_tracking_raw = _last_ack_raw = -1;
        _torque_command_known = false;
        reset_stall_detection();
        Servo::setTorqueEnabled(false);
        // Send the emergency torque-off now; verify on a later worker tick
        // so the interrupted owner's receipt observes the quarantine.
        if (_scs_bus.EnableTorque(_config.id, 0) != 1)
            fault(FaultOp::Write, _quarantine_identity, -1, kTxFailed);
        observe_protocol(_quarantine_identity, -1);
    }
    void recover_communication_locked(uint32_t now) {
        if (now - _recovery_at < 200) return;
        _recovery_at = now;
        if (_scs_bus.EnableTorque(_config.id, 0) != 1)
            fault(FaultOp::Write, _quarantine_identity, -1, kTxFailed);
        observe_protocol(_quarantine_identity, -1);
        const int torque = _scs_bus.ReadToqueEnable(_config.id);
        observe_protocol(_quarantine_identity, -1);
        if (torque != 0) return;
        uint8_t error = 0;
        const int raw = read_position_with_retry(error, _quarantine_identity, -1);
        if (!is_raw_pos_valid(raw)) return;
        const int moving = _scs_bus.ReadMove(_config.id);
        observe_protocol(_quarantine_identity, -1);
        if (moving != 0) return;
        stop_motion_at_angle(raw_pos_to_angle(raw));
        _physical_identity = {};
        _torque_command_known = true;
        _move_read_failed = _sweep_stop_waiting = false;
        _communication_quarantined = false;
        ESP_LOGI("ScsServo", "[SERVO_RECOVERY] id=%d raw=%d torque_off=1", _config.id, raw);
    }
    int _last_tracking_raw = -1;
    int _last_ack_raw = -1;
    int _last_ack_rate = -1;
    uint32_t _last_ack_revision = 0, _last_ack_tick = 0;
    static constexpr uint32_t kNormalRefreshMs = 250;
    int _monitor_target = -1;
    int _feedback_position = -1;
    std::unique_ptr<MeasuredPoseHistory,decltype(&heap_caps_free)> pose_history_{nullptr,&heap_caps_free};
    int _last_valid_position = -1;
    uint32_t _last_valid_tick = 0;
    uint32_t _feedback_tick = 0;
    bool _feedback_bulk = false;
    uint32_t _diag_tick = 0, _stall_last_valid_tick = 0;
    // The last transmitted position may still belong to the previous revision.
    CommandIdentity _physical_identity{};
    enum class FaultOp : unsigned { Position, Feedback, Write, State, Ack, HeaderId, HeaderLength, Count };
    static constexpr uint8_t kTxFailed = 0xff, kAckInvalid = 0xfe, kModeFailed = 0xfd;
    std::array<ServoFaultLog, static_cast<unsigned>(FaultOp::Count)> _faults{};
    uint32_t _reported_ack_invalid=0;
    uint32_t _reported_header_id[2]{}, _reported_header_length[2]{};

    static constexpr uint32_t kStallFeedbackIntervalMs = 50;
    static constexpr int kStallMinTargetDeltaRaw       = 8;
    static constexpr int kStallMaxPositionDeltaRaw     = 1;
    static constexpr int kStallCurrentRiseThreshold    = 80;
    static constexpr int kStallLoadRiseThreshold       = 150;
    static constexpr int kStallCurrentAbsThreshold     = 350;
    static constexpr int kStallLoadAbsThreshold        = 650;
    static constexpr int kStallConfirmSamples          = 2;

    uint32_t _last_stall_check_tick = 0;
    int _last_stall_raw_pos         = 0;
    int _last_stall_current_abs     = 0;
    int _last_stall_load_abs        = 0;
    int _last_stall_direction       = 0;
    int _stall_confirm_count        = 0;
    bool _last_stall_feedback_valid = false;
    unsigned _stall_feedback_failures = 0;

    static const char* communication_error_name(uint8_t error)
    {
        switch (error) {
            case 0: return "invalid_range";
            case ERR_NO_REPLY: return "no_reply";
            case ERR_CRC_CMP: return "checksum";
            case ERR_SLAVE_ID: return "wrong_id";
            case ERR_BUFF_LEN: return "wrong_length";
            case kTxFailed: return "tx_failed";
            case kAckInvalid: return "ack_invalid";
            case kModeFailed: return "mode_failed";
            default: return "unknown";
        }
    }

    // Caller holds _scs_bus_mutex. A single retry filters an isolated UART
    // reply loss without hiding a persistent wiring, power or servo fault.
    int read_position_with_retry(uint8_t& communication_error, CommandIdentity receipt = {}, int target = -1)
    {
        int current_pos = _scs_bus.ReadPos(_config.id);
        communication_error = _scs_bus.getLastError();
        observe_protocol(receipt, target);
        if (is_raw_pos_valid(current_pos)) { cache_position(current_pos, false); return current_pos; }
        if (current_pos < 0 && communication_error != 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            current_pos = _scs_bus.ReadPos(_config.id);
            communication_error = _scs_bus.getLastError();
            observe_protocol(receipt, target);
            if (is_raw_pos_valid(current_pos)) { cache_position(current_pos, false); return current_pos; }
        }
        fault(FaultOp::Position, receipt, target, communication_error);
        return current_pos;
    }

    void cache_position(int raw, bool bulk)
    {
        _feedback_position = raw;
        _feedback_tick = GetHAL().millis();
        _last_valid_position = raw;
        _last_valid_tick = _feedback_tick;
        _feedback_bulk = bulk;
        if (pose_history_) pose_history_->Record(_feedback_tick,raw_pos_to_angle(raw));
    }

    void remember_target(int raw, CommandIdentity receipt)
    {
        _monitor_target = raw;
        _physical_identity = receipt;
    }
    CommandIdentity feedback_identity() const
    {
        return _torque_commanded_enabled && _monitor_target >= 0 ? _physical_identity : CommandIdentity{};
    }
    void emit_fault(FaultOp op, const ServoFaultSample& sample, uint32_t first, uint32_t count)
    {
        static constexpr const char* names[] = {"pos", "feedback", "write", "state", "ack", "header_id", "header_len"};
        if (op == FaultOp::HeaderId || op == FaultOp::HeaderLength) {
            ESP_LOGW("ScsServo", "[SERVO_FAULT] event_id=%lu type=%u rev=%lu id=%d op=%s err=%s n=%lu at=%lu-%lu long=%u addr=%u rx_id=%u rx_len=%u",
                (unsigned long)sample.command.event.generation, (unsigned)sample.command.event.type,
                (unsigned long)sample.command.revision, _config.id, names[static_cast<unsigned>(op)],
                communication_error_name(sample.error), (unsigned long)count, (unsigned long)first,
                (unsigned long)sample.at, (unsigned)sample.long_read, (unsigned)sample.address,
                (unsigned)sample.rx_id, (unsigned)sample.rx_length);
            return;
        }
        ESP_LOGW("ScsServo", "[SERVO_FAULT] event_id=%lu type=%u rev=%lu id=%d op=%s err=%s n=%lu at=%lu-%lu target=%d actual=%d age=%lu",
            (unsigned long)sample.command.event.generation, (unsigned)sample.command.event.type,
            (unsigned long)sample.command.revision, _config.id, names[static_cast<unsigned>(op)],
            communication_error_name(sample.error), (unsigned long)count, (unsigned long)first,
            (unsigned long)sample.at, sample.target, sample.actual, (unsigned long)sample.actual_age);
    }
    void fault(FaultOp op, CommandIdentity receipt, int target, uint8_t error, uint32_t count = 1,
               uint8_t addr = 0, uint8_t rx_id = 0, uint8_t rx_len = 0, uint8_t long_read = 0)
    {
        const uint32_t now = GetHAL().millis();
        ServoFaultSample sample{receipt, now, target, _last_valid_position,
                                _last_valid_position < 0 ? 0 : now - _last_valid_tick, error,
                                addr, rx_id, rx_len, long_read};
        _faults[static_cast<unsigned>(op)].Record(sample, count,
            [&](const auto& value, uint32_t first, uint32_t n) { emit_fault(op, value, first, n); });
    }
    // Called with the bus lock immediately after a transaction, never with
    // the UI's current event. Protocol counters used for ACK acceptance remain monotonic.
    void observe_protocol(CommandIdentity receipt, int target)
    {
        const auto invalid = _scs_bus.getWriteAckDiagnostic(_config.id).invalid;
        if (invalid != _reported_ack_invalid)
            fault(FaultOp::Ack, receipt, target, kAckInvalid, invalid - _reported_ack_invalid);
        _reported_ack_invalid = invalid;
        for (int kind = 0; kind < 2; ++kind) {
            const auto& d = _scs_bus.getReadHeaderDiagnostic(_config.id, kind != 0);
            if (d.wrong_id != _reported_header_id[kind])
                fault(FaultOp::HeaderId, receipt, target, ERR_SLAVE_ID, d.wrong_id - _reported_header_id[kind],
                      d.address, d.rx_id, d.rx_length, static_cast<uint8_t>(kind));
            if (d.wrong_length != _reported_header_length[kind])
                fault(FaultOp::HeaderLength, receipt, target, ERR_BUFF_LEN, d.wrong_length - _reported_header_length[kind],
                      d.address, d.rx_id, d.rx_length, static_cast<uint8_t>(kind));
            _reported_header_id[kind] = d.wrong_id;
            _reported_header_length[kind] = d.wrong_length;
        }
    }
    void report_bus_stats()
    {
        const uint32_t now = GetHAL().millis();
        if (now - _diag_tick < 1000) return;
        _diag_tick = now;
        {
            std::lock_guard<std::mutex> bus_lock(_scs_bus_mutex);
            // Unclassified residual protocol faults and shared UART errors
            // deliberately carry no motion identity.
            observe_protocol({}, -1);
            _scs_bus.reportDiagnostics();
        }
        const uint32_t flush_now = GetHAL().millis();
        for (unsigned i = 0; i < _faults.size(); ++i)
            _faults[i].FlushDue(flush_now, [&](const auto& value, uint32_t first, uint32_t n) {
                emit_fault(static_cast<FaultOp>(i), value, first, n);
            });
    }

    static int abs_int(int value)
    {
        return value < 0 ? -value : value;
    }

    bool is_raw_pos_valid(int raw_pos) const
    {
        return raw_pos >= _config.rawPosLimit.x && raw_pos <= _config.rawPosLimit.y;
    }

    int raw_pos_to_angle(int raw_pos) const
    {
        return (raw_pos - _zero_pos) * 5 * 10 / 16;
    }

    void reset_runtime_limits()
    {
        _runtime_raw_pos_limit = _config.rawPosLimit;
        if (pose_history_) pose_history_->Reset();
        _last_valid_position = -1;
        _monitor_target = -1;
        _physical_identity = {};
        _feedback_position = -1;
        _last_tracking_raw = -1;
        _last_ack_raw = -1;
        set_angle_limit(_config.angleLimit);
        reset_stall_detection();
    }

    void reset_stall_detection()
    {
        _last_stall_feedback_valid = false;
        _last_stall_direction      = 0;
        _stall_confirm_count       = 0;
    }

    bool update_stall_protection(int target_raw_pos)
    {
        if (!_config.enableStallProtection) {
            return false;
        }

        const uint32_t now = GetHAL().millis();
        if (now - _last_stall_check_tick < kStallFeedbackIntervalMs) {
            return false;
        }
        _last_stall_check_tick = now;

        // A failed bulk sample does not erase a still-fresh measured
        // position from a separate short read. Stall history is invalidated
        // below, independently from the position cache.
        const auto receipt = feedback_identity();
        int feedback = _scs_bus.FeedBack(_config.id);
        observe_protocol(receipt, target_raw_pos);
        // A single retry filters an isolated lost sample, including the
        // first sample after a reset (motion start), which otherwise logs
        // a fault on every move. Consecutive failures stop retrying so a
        // persistent outage does not double bus load.
        if (feedback < 0 && (_last_stall_feedback_valid || _stall_feedback_failures == 0)) {
            feedback = _scs_bus.FeedBack(_config.id);
            observe_protocol(receipt, target_raw_pos);
        }
        if (feedback < 0) {
            ++_stall_feedback_failures;
            fault(FaultOp::Feedback, receipt, target_raw_pos, _scs_bus.getLastError());
            reset_stall_detection();
            return false;
        }

        const int current_raw_pos = _scs_bus.ReadPos(-1);
        const int current_abs     = abs_int(_scs_bus.ReadCurrent(-1));
        const int load_abs        = abs_int(_scs_bus.ReadLoad(-1));

        if (!is_raw_pos_valid(current_raw_pos)) {
            fault(FaultOp::Feedback, receipt, target_raw_pos, 0);
            reset_stall_detection();
            return false;
        }
        _stall_feedback_failures = 0;
        cache_position(current_raw_pos, true);
        // Do not compare stale samples after a long interruption.
        if (_feedback_tick - _stall_last_valid_tick > 150) reset_stall_detection();
        _stall_last_valid_tick = _feedback_tick;

        const int target_delta = target_raw_pos - current_raw_pos;
        if (abs_int(target_delta) < kStallMinTargetDeltaRaw) {
            reset_stall_detection();
            return false;
        }

        const int direction = target_delta > 0 ? 1 : -1;
        if (_last_stall_feedback_valid && direction == _last_stall_direction) {
            const int pos_delta = abs_int(current_raw_pos - _last_stall_raw_pos);
            const bool position_stuck = pos_delta <= kStallMaxPositionDeltaRaw;
            const bool current_spike  = current_abs >= kStallCurrentAbsThreshold ||
                                       current_abs - _last_stall_current_abs >= kStallCurrentRiseThreshold;
            const bool load_spike = load_abs >= kStallLoadAbsThreshold ||
                                    load_abs - _last_stall_load_abs >= kStallLoadRiseThreshold;

            if (position_stuck && (current_spike || load_spike)) {
                _stall_confirm_count++;
            } else {
                _stall_confirm_count = 0;
            }
        } else {
            _stall_confirm_count = 0;
        }

        _last_stall_raw_pos         = current_raw_pos;
        _last_stall_current_abs     = current_abs;
        _last_stall_load_abs        = load_abs;
        _last_stall_direction       = direction;
        _last_stall_feedback_valid = true;

        if (_stall_confirm_count < kStallConfirmSamples) {
            return false;
        }

        handle_stall(current_raw_pos, direction, current_abs, load_abs);
        return true;
    }

    void handle_stall(int raw_pos, int direction, int current_abs, int load_abs)
    {
        int angle = raw_pos_to_angle(raw_pos);
        angle     = uitk::clamp(angle, _config.angleLimit.x, _config.angleLimit.y);

        auto angle_limit = getAngleLimit();
        if (direction > 0) {
            if (raw_pos < _runtime_raw_pos_limit.y) {
                _runtime_raw_pos_limit.y = raw_pos;
            }
            if (angle < angle_limit.y) {
                angle_limit.y = angle;
            }
        } else {
            if (raw_pos > _runtime_raw_pos_limit.x) {
                _runtime_raw_pos_limit.x = raw_pos;
            }
            if (angle > angle_limit.x) {
                angle_limit.x = angle;
            }
        }
        const auto receipt = feedback_identity();
        set_angle_limit(angle_limit);
        stop_motion_at_angle(angle);
        reset_stall_detection();

        check_mode(Mode::Position);
        const CommandIdentity hold{receipt.event, getCommandRevision()};
        const bool sent = _scs_bus.WritePos(_config.id, raw_pos, 20, 0) == 1;
        observe_protocol(hold, raw_pos);
        if (!sent) fault(FaultOp::Write, hold, raw_pos, kTxFailed);
        // Preserve the existing protection target. An unconfirmed new target
        // must not inherit the previous command identity.
        remember_target(raw_pos, sent ? hold : CommandIdentity{});
        _feedback_position = -1;
        _last_tracking_raw = -1;
        _last_ack_raw = -1;

        ESP_LOGW("ScsServo", "[SERVO_STALL] event_id=%lu type=%u rev=%lu id=%d raw=%d angle=%d dir=%d current=%d load=%d limit=[%d,%d]",
                 (unsigned long)receipt.event.generation, (unsigned)receipt.event.type, (unsigned long)receipt.revision,
                 _config.id, raw_pos, angle, direction, current_abs, load_abs, angle_limit.x, angle_limit.y);
    }

    void check_mode(Mode targetMode)
    {
        if (targetMode == _current_mode) {
            return;
        }

        _feedback_position = -1;
        _last_tracking_raw = -1;
        _last_ack_raw = -1;
        const auto receipt = targetMode == Mode::Position ? _command_identity : CommandIdentity{};
        const bool mode_sent = _scs_bus.SwitchMode(_config.id, static_cast<uint8_t>(targetMode)) >= 0;
        if (!mode_sent)
            fault(FaultOp::Write, receipt, -1, kModeFailed);
        observe_protocol(receipt, -1);
        if (mode_sent) _current_mode = targetMode;
    }
};

void Hal::servo_init()
{
    mclog::tagInfo("HAL-Servo", "init");

    if (!_scs_bus.begin(UART_NUM_1, 1000000, 6, 7)) {
        mclog::tagError("HAL-Servo", "failed to initialize UART1");
    }
    // Keep optional write ACK semantics; the driver collects and validates
    // replies without making a missing ACK a mandatory write failure.
    _scs_bus.Level = 0;

    ServoConfig_t yaw_servo_config;
    yaw_servo_config.id                     = 1;
    yaw_servo_config.defaultZeroPos         = 460;
    yaw_servo_config.angleLimit             = Vector2i(-1280, 1280);
    yaw_servo_config.rawPosLimit            = Vector2i(0, 1000);
    yaw_servo_config.settingNs              = "servo";
    yaw_servo_config.settingZeroPositionKey = "zero_pos_1";
    yaw_servo_config.enablePwmMode          = true;

    ServoConfig_t pitch_servo_config;
    pitch_servo_config.id                     = 2;
    pitch_servo_config.defaultZeroPos         = 620;
    pitch_servo_config.angleLimit             = Vector2i(30, 870);
    pitch_servo_config.rawPosLimit            = Vector2i(0, 1000);
    pitch_servo_config.settingNs              = "servo";
    pitch_servo_config.settingZeroPositionKey = "zero_pos_2";
    pitch_servo_config.enableStallProtection  = true;

    auto yaw_servo   = std::make_unique<ScsServo>(yaw_servo_config);
    auto pitch_servo = std::make_unique<ScsServo>(pitch_servo_config);
    auto motion      = std::make_unique<Motion>(std::move(yaw_servo), std::move(pitch_servo));
    motion->init();

    GetStackChan().attachMotion(std::move(motion));
}
