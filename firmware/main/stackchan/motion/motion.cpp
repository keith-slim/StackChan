/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "motion.h"
#include "motion_math.h"
#include "servo_executor.h"
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <esp_heap_caps.h>
#include <freertos/task.h>
#include <esp_log.h>

using namespace uitk;
using namespace stackchan::motion;

void Motion::init()
{
    _yaw_servo->init();
    _pitch_servo->init();
    _worker_stop.store(false);
    executor::done = xSemaphoreCreateBinaryStatic(&executor::done_storage);
    _worker_running.store(true);
    if (!executor::done || xTaskCreateWithCaps(UpdateWorker, "servo_update", 4096, this, 4, nullptr,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        _worker_running.store(false);
        ESP_LOGW("Motion", "Servo PSRAM task allocation failed; using existing update path");
    } else {
        // Initialization has finished before publishing the worker to callers.
        while (!executor::owner.load(std::memory_order_acquire)) vTaskDelay(1);
    }
}

Motion::~Motion()
{
    std::lock_guard<std::mutex> lock(executor::submit_mutex);
    _worker_stop.store(true);
    if (auto task = executor::owner.load(std::memory_order_acquire)) xTaskNotifyGive(task);
    while (_worker_running.load()) vTaskDelay(1);
}

void Motion::UpdateWorker(void* arg)
{
    auto* self = static_cast<Motion*>(arg);
    executor::owner.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);
    const TickType_t period = pdMS_TO_TICKS(20) ? pdMS_TO_TICKS(20) : 1;
    TickType_t last = xTaskGetTickCount() - period;

    while (!self->_worker_stop.load()) {
        self->_yaw_servo->servicePriorityStop();
        self->_pitch_servo->servicePriorityStop();
        executor::service();
        const TickType_t now = xTaskGetTickCount();
        const TickType_t elapsed = now - last;
        if (elapsed >= period) {
            last += (elapsed / period) * period;
            self->updateServos();
        }
        const TickType_t spent = xTaskGetTickCount() - last;
        if (spent < period) ulTaskNotifyTake(pdTRUE, period - spent);
    }
    executor::owner.store(nullptr, std::memory_order_release);
    self->_worker_running.store(false);
    vTaskDeleteWithCaps(nullptr);
}

void Motion::update()
{
    // Preserve the original path if task allocation fails.
    if (!_worker_running.load()) updateServos();
}

void Motion::updateServos()
{
    _yaw_servo->update();
    _yaw_servo->servicePriorityStop();
    _pitch_servo->servicePriorityStop();
    executor::service(); // dispatch before lower-priority pitch monitoring
    _pitch_servo->update();
}

Servo& Motion::yawServo()
{
    return *_yaw_servo;
}

Servo& Motion::pitchServo()
{
    return *_pitch_servo;
}

void Motion::moveYaw(int angle)
{
    _yaw_servo->move(angle);
}

void Motion::moveYawWithSpeed(int angle, int speed)
{
    _yaw_servo->moveWithSpeed(angle, speed);
}

void Motion::movePitch(int angle)
{
    _pitch_servo->move(angle);
}

void Motion::movePitchWithSpeed(int angle, int speed, events::Token event)
{
    _pitch_servo->moveWithSpeed(angle, speed, event);
}

void Motion::move(int yawAngle, int pitchAngle)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->move(yawAngle);
        _pitch_servo->move(pitchAngle);
    });
}

void Motion::moveWithSpeed(int yawAngle, int pitchAngle, int speed, events::Token event)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->moveWithSpeed(yawAngle, speed, event);
        _pitch_servo->moveWithSpeed(pitchAngle, speed, event);
    });
}

void Motion::trackWithSpeed(int yawAngle, int pitchAngle, int speed)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->trackWithSpeed(yawAngle, speed);
        _pitch_servo->trackWithSpeed(pitchAngle, speed);
    });
}

void Motion::moveWithDuration(int yawAngle, int pitchAngle, uint32_t duration_ms, uint32_t now, events::Token event)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->moveWithDuration(yawAngle, duration_ms, now, event);
        _pitch_servo->moveWithDuration(pitchAngle, duration_ms, now, event);
    });
}

void Motion::cancelTimedMove()
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->cancelTimedMove();
        _pitch_servo->cancelTimedMove();
    });
}

void Motion::moveRelativeFrom(const uitk::Vector2i& origin, int yawDelta, int pitchDelta, int speed, events::Token event)
{
    const auto yaw_limit = _yaw_servo->getAngleLimit();
    const auto pitch_limit = _pitch_servo->getAngleLimit();
    moveWithSpeed(
        clampRelativeAngle(origin.x, yawDelta, yaw_limit.x, yaw_limit.y),
        clampRelativeAngle(origin.y, pitchDelta, pitch_limit.x, pitch_limit.y),
        speed, event);
}

void Motion::goHome(int speed)
{
    moveWithSpeed(0, 0, speed);
}

void Motion::stop()
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->move(_yaw_servo->getCurrentAngle());
        _pitch_servo->move(_pitch_servo->getCurrentAngle());
    });
}

void Motion::lookAtNormalized(float x, float y, int speed, events::Token event)
{
    auto angles = calculateNormalizedLookAngles(
        x, y, _yaw_servo->getAngleLimit().x, _yaw_servo->getAngleLimit().y, _pitch_servo->getAngleLimit().x, _pitch_servo->getAngleLimit().y);
    moveWithSpeed(angles.yaw, angles.pitch, speed, event);
}

void Motion::lookAtPoint(float x, float y, float z, int speed)
{
    auto angles = calculatePointLookAngles(x, y, z);
    moveWithSpeed(angles.yaw, angles.pitch, speed);
}

bool Motion::isMoving()
{
    bool moving = false;
    executor::invoke([&] { moving = _yaw_servo->isMoving() || _pitch_servo->isMoving(); });
    return moving;
}

int Motion::getCurrentYawAngle()
{
    return _yaw_servo->getCurrentAngle();
}

int Motion::getCurrentPitchAngle()
{
    return _pitch_servo->getCurrentAngle();
}

uitk::Vector2i Motion::getCurrentAngles()
{
    uitk::Vector2i result(0, 0);
    executor::invoke([&] {
        result = uitk::Vector2i(_yaw_servo->getCurrentAngle(), _pitch_servo->getCurrentAngle());
    });
    return result;
}

void Motion::setTorqueEnabled(bool enabled)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->setTorqueEnabled(enabled);
        _pitch_servo->setTorqueEnabled(enabled);
    });
}

void Motion::setAutoTorqueReleaseEnabled(bool enabled)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->setAutoTorqueReleaseEnabled(enabled);
        _pitch_servo->setAutoTorqueReleaseEnabled(enabled);
    });
}

void Motion::setAutoAngleSyncEnabled(bool enabled)
{
    // Submit a paired operation as one owner request, not two independently interleaved calls.
    executor::invoke([&] {
        _yaw_servo->setAutoAngleSyncEnabled(enabled);
        _pitch_servo->setAutoAngleSyncEnabled(enabled);
    });
}

void Motion::setModifyLock(bool locked)
{
    _is_modify_locked = locked;
}

bool Motion::isModifyLocked()
{
    return _is_modify_locked;
}
