#include "control.h"
#include "angle_math.h"
#include "ble_control.h"
#include "controller.h"
#include "emg.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "protocol.h"
#include <math.h>
#include <stdatomic.h>

static portMUX_TYPE guard = portMUX_INITIALIZER_UNLOCKED;
static bool bluetooth_owner;
static uint32_t stop_generation;
static atomic_bool pending_stop;
static SemaphoreHandle_t command_mutex;
void control_init(void)
{
    command_mutex = xSemaphoreCreateMutex();
    configASSERT(command_mutex);
}
void control_command_lock(void)
{
    xSemaphoreTake(command_mutex, portMAX_DELAY);
}
void control_command_unlock(void)
{
    xSemaphoreGive(command_mutex);
}
static angle_state angle = {
    .config = {1, 1, 0, 120, 40, 720, 7200, 0.5f},
    .pineapple_mode = true,
};

bool control_bluetooth(void)
{
    portENTER_CRITICAL(&guard);
    bool result = bluetooth_owner;
    portEXIT_CRITICAL(&guard);
    return result;
}

void control_stop(void)
{
    portENTER_CRITICAL(&guard);
    bool auto_was_enabled = angle.automatic;
    angle.enabled = false;
    angle.automatic = false;
    angle.recovering = false;
    angle.waiting_for_fft = false;
    angle.velocity = 0;
    ++stop_generation;
    portEXIT_CRITICAL(&guard);
    emg_control_disable();
    controller_inhibit(true);
    if (auto_was_enabled) {
        emg_resend_parameters(0, 0);
        emg_resend_parameters(1, 0);
    }
}

void control_queue_stop(void)
{
    atomic_store(&pending_stop, true);
}

void control_service_stop(void)
{
    if (atomic_exchange(&pending_stop, false)) {
        control_stop();
    }
}

uint8_t control_handoff(bool bluetooth)
{
    // Failure to start BLE must never strand USB control.
    if (bluetooth && !ble_control_available()) {
        return STATUS_NOT_READY;
    }
    control_stop();
    portENTER_CRITICAL(&guard);
    if (bluetooth_owner != bluetooth) {
        angle.calibrated = false;
    }
    bluetooth_owner = bluetooth;
    portEXIT_CRITICAL(&guard);
    ble_control_advertise(bluetooth);
    return STATUS_OK;
}

angle_state angle_snapshot(void)
{
    portENTER_CRITICAL(&guard);
    angle_state result = angle;
    portEXIT_CRITICAL(&guard);
    return result;
}

bool angle_validate(const angle_config *c)
{
    return angle_math_valid(c);
}

uint8_t angle_configure(const angle_config *c)
{
    if (!angle_validate(c)) {
        return STATUS_INVALID;
    }
    portENTER_CRITICAL(&guard);
    if (angle.enabled) {
        portEXIT_CRITICAL(&guard);
        return STATUS_NOT_READY;
    }
    if (angle.config.ratio != c->ratio || angle.config.direction != c->direction) {
        angle.calibrated = false;
    }
    angle.config = *c;
    portEXIT_CRITICAL(&guard);
    return STATUS_OK;
}

uint8_t angle_calibrate(void)
{
    // Some RobStride firmware emits feedback only after zero-speed Enable.
    controller_status_t motor = controller_status();
    if (!motor.ready || motor.fault) {
        return STATUS_NOT_READY;
    }
    control_stop();
    controller_inhibit(false);
    controller_request_output(true, 0);
    motor_feedback feedback = controller_feedback();
    for (unsigned i = 0;
         i < 20 && (!feedback.valid || (uint64_t)esp_timer_get_time() - feedback.time_us >= 100000);
         ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
        feedback = controller_feedback();
    }
    control_stop();
    if (!feedback.valid || (uint64_t)esp_timer_get_time() - feedback.time_us >= 100000) {
        return STATUS_NOT_READY;
    }
    control_stop();
    portENTER_CRITICAL(&guard);
    angle.zero = feedback.position_rad;
    angle.previous_encoder = angle.unwrapped_encoder = feedback.position_rad;
    angle.encoder_initialized = true;
    angle.target = angle.measured = 0;
    angle.calibrated = true;
    portEXIT_CRITICAL(&guard);
    return STATUS_OK;
}

void angle_reset(void)
{
    control_stop();
    portENTER_CRITICAL(&guard);
    angle = (angle_state){.config = {1, 1, 0, 120, 40, 720, 7200, 0.5f},
                          .pineapple_mode = true};
    portEXIT_CRITICAL(&guard);
}

uint32_t control_stop_token(void)
{
    portENTER_CRITICAL(&guard);
    uint32_t token = stop_generation;
    portEXIT_CRITICAL(&guard);
    return token;
}

static uint8_t enable_position(bool automatic, uint8_t slot, uint32_t revision, float maximum,
                               uint32_t start_generation)
{
    motor_feedback feedback = controller_feedback();
    controller_status_t motor = controller_status();
    angle_state state = angle_snapshot();
    if (!state.calibrated || state.enabled || !motor.ready || motor.fault) {
        return STATUS_NOT_READY;
    }
    if (start_generation != control_stop_token() || atomic_load(&pending_stop)) {
        return STATUS_CANCELLED;
    }
    if (!feedback.valid || (uint64_t)esp_timer_get_time() - feedback.time_us >= 100000) {
        controller_inhibit(false);
        controller_request_output(true, 0);
        for (unsigned i = 0; i < 20; ++i) {
            vTaskDelay(pdMS_TO_TICKS(10));
            feedback = controller_feedback();
            if (feedback.valid && (uint64_t)esp_timer_get_time() - feedback.time_us < 100000) {
                break;
            }
        }
        controller_request_output(false, 0);
        motor = controller_status();
        if (!feedback.valid || (uint64_t)esp_timer_get_time() - feedback.time_us >= 100000 ||
            motor.fault) {
            controller_inhibit(true);
            return STATUS_NOT_READY;
        }
    }
    if (!automatic) {
        emg_control_disable();
    }
    portENTER_CRITICAL(&guard);
    if (start_generation != stop_generation) {
        portEXIT_CRITICAL(&guard);
        return STATUS_CANCELLED;
    }
    float unused;
    angle_math_step(&angle, feedback.position_rad, feedback.velocity_rad_s, true, &unused);
    float low = bluetooth_owner ? 0 : angle.config.minimum;
    float high = automatic || bluetooth_owner ? maximum : angle.config.maximum;
    angle.enabled = true;
    angle.automatic = automatic;
    angle.waiting_for_fft = false;
    angle.mobile_limits = bluetooth_owner;
    angle.profile_slot = slot;
    angle.profile_revision = revision;
    angle.automatic_maximum = maximum;
    angle.target = fminf(high, fmaxf(low, angle.measured));
    angle.recovering = angle.target != angle.measured;
    angle.recovery_finished = (uint64_t)esp_timer_get_time();
    angle.velocity = 0;
    portEXIT_CRITICAL(&guard);
    controller_inhibit(false);
    if (start_generation != control_stop_token() || atomic_load(&pending_stop)) {
        control_stop();
        return STATUS_CANCELLED;
    }
    return STATUS_OK;
}

uint8_t angle_enable(bool enabled)
{
    if (!enabled) {
        control_stop();
        return STATUS_OK;
    }
    return enable_position(false, 0, 0, 120, control_stop_token());
}

uint8_t angle_enable_profile(uint8_t slot, uint32_t revision, float maximum, uint32_t token)
{
    return enable_position(true, slot, revision, maximum, token);
}

uint8_t angle_target(float target)
{
    if (!isfinite(target)) {
        return STATUS_INVALID;
    }
    portENTER_CRITICAL(&guard);
    if (!angle.enabled || angle.automatic || angle.recovering) {
        portEXIT_CRITICAL(&guard);
        return STATUS_NOT_READY;
    }
    float low = angle.mobile_limits ? 0 : angle.config.minimum;
    float high = angle.mobile_limits ? 120 : angle.config.maximum;
    angle.target = fminf(high, fmaxf(low, target));
    portEXIT_CRITICAL(&guard);
    return STATUS_OK;
}

void angle_set_pineapple(bool enabled)
{
    portENTER_CRITICAL(&guard);
    angle.pineapple_mode = enabled;
    portEXIT_CRITICAL(&guard);
}

bool angle_output(float encoder, float measured_velocity, bool fresh, float *velocity)
{
    uint64_t now = (uint64_t)esp_timer_get_time();
    angle_state state = angle_snapshot();
    bool neutral = false;
    emg_profile_decision decision = state.enabled && state.automatic
                                        ? emg_profile_control(&neutral)
                                        : (emg_profile_decision){0};
    portENTER_CRITICAL(&guard);
    bool recovering = angle.recovering;
    angle.neutral_yield = neutral && decision.valid &&
                          decision.published_us > angle.recovery_finished &&
                          state.profile_revision == angle.profile_revision &&
                          state.profile_slot == angle.profile_slot;
    if (angle.enabled && angle.automatic && fresh && !recovering &&
        state.profile_revision == angle.profile_revision &&
        state.profile_slot == angle.profile_slot) {
        angle_math_auto_target(&angle, decision.valid,
                               decision.published_us > angle.recovery_finished, decision.velocity);
    }
    bool enabled = angle_math_step(&angle, encoder, measured_velocity, fresh, velocity);
    if (recovering && !angle.recovering) {
        angle.recovery_finished = now;
    }
    portEXIT_CRITICAL(&guard);
    return enabled;
}

uint8_t control_ble_command(uint8_t operation, const uint8_t *p, size_t n)
{
    if (operation == 7 && n == 0) {
        control_stop();
        return STATUS_OK;
    }
    if (!control_bluetooth()) {
        return STATUS_CONTROL_OWNER;
    }
    angle_config c = angle_snapshot().config;
    switch (operation) {
    case 1:
        return n ? STATUS_INVALID : angle_snapshot().enabled ? STATUS_NOT_READY : angle_calibrate();
    case 2:
        if (n != 8) {
            return STATUS_INVALID;
        }
        c.minimum = 0;
        c.maximum = 120;
        if (read_float(p) != c.minimum || read_float(p + 4) != c.maximum) {
            return STATUS_INVALID;
        }
        return angle_configure(&c);
    case 3:
        if (n != 5) {
            return STATUS_INVALID;
        }
        c.ratio = read_float(p);
        c.direction = (int8_t)p[4];
        return angle_configure(&c);
    case 4:
        if (n != 16) {
            return STATUS_INVALID;
        }
        c.gain = read_float(p);
        c.speed = read_float(p + 4);
        c.acceleration = read_float(p + 8);
        c.deadband = read_float(p + 12);
        return angle_configure(&c);
    case 5:
        return n == 4 ? angle_target(read_float(p)) : STATUS_INVALID;
    case 6:
        return n == 1 && p[0] <= 1 ? angle_enable(p[0] != 0) : STATUS_INVALID;
    default:
        return STATUS_INVALID;
    }
}
