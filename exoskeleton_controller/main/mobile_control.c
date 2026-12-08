#include "mobile_control.h"
#include "control.h"
#include "controller.h"
#include "esp_timer.h"
#include "mobile_profile.h"
#include "mobile_stream.h"
#include "sd_record.h"
#include <string.h>

// Owned by the BLE worker, with profile application serialized against USB.
static mobile_profile running;
static mobile_profile preview;
static unsigned preview_slot, profile_board_mask;
static struct {
    unsigned slot;
    uint32_t revision;
    unsigned size, received;
    uint8_t bytes[MOBILE_PROFILE_BYTES];
} upload;

static void clear_stream(void)
{
    mobile_stream_configure(0, 0, 23);
    preview_slot = 0;
}

static void stop_stream(void)
{
    bool owns_preview = preview_slot && control_bluetooth() && !angle_snapshot().enabled;
    clear_stream();
    sd_record_stop();
    if (owns_preview) {
        emg_activate(false);
    }
}

void mobile_control_disconnected(void)
{
    sd_record_download_close();
    upload.size = upload.received = 0;
    if (preview_slot) {
        control_command_lock();
        stop_stream();
        control_command_unlock();
    } else {
        clear_stream();
    }
}

bool mobile_profile_in_use(void)
{
    angle_state a = angle_snapshot();
    return a.automatic || mobile_stream_mask();
}

static uint8_t apply(const mobile_profile *profile, float *maximum, bool raw_only)
{
    mobile_profile_settings settings;
    if (!mobile_profile_decode(profile->bytes, profile->size, &settings)) {
        return STATUS_INVALID;
    }
    profile_board_mask = settings.emg.board_mask;
    *maximum = settings.maximum_angle;
    uint8_t status =
        raw_only ? emg_profile_apply_raw(&settings.emg) : emg_profile_apply(&settings.emg);
    for (unsigned b = 0; b < 2 && !status; ++b) {
        if (profile_board_mask & (1u << b)) {
            status = emg_resend_parameters(b, settings.resend_ms);
        }
    }
    if (status) {
        emg_resend_parameters(0, 0);
        emg_resend_parameters(1, 0);
    }
    return status;
}

static uint8_t read_profile(const uint8_t *p, uint8_t *reply, size_t *size)
{
    angle_state a = angle_snapshot();
    const mobile_profile *profile;
    if (p[0] == MOBILE_PROFILE_ACTIVE_SLOT && a.enabled && a.automatic) {
        profile = &running;
    } else {
        uint8_t status = mobile_profiles_open();
        if (status) {
            return status;
        }
        profile = mobile_profile_get(p[0]);
    }
    unsigned offset = read_u16(p + 1);
    if (!profile || offset >= profile->size + 4u) {
        return STATUS_INVALID;
    }
    uint8_t bytes[4];
    uint8_t *out = bytes;
    write_u32(&out, profile->revision);
    unsigned total = profile->size + 4;
    out = reply;
    write_u16(&out, total);
    for (unsigned index = offset; index < total && out - reply < 15; ++index) {
        *out++ = index < 4 ? bytes[index] : profile->bytes[index - 4];
    }
    *size = out - reply;
    return STATUS_OK;
}

static uint8_t enable_auto(const uint8_t *p, unsigned mtu)
{
    uint32_t token = control_stop_token();
    angle_state a = angle_snapshot();
    if (a.enabled || !a.calibrated) {
        return STATUS_NOT_READY;
    }
    uint8_t status = mobile_profiles_open();
    if (status) {
        return status;
    }
    const mobile_profile *profile = mobile_profile_get(p[0]);
    if (!profile || profile->revision != read_u32(p + 1)) {
        return STATUS_CANCELLED;
    }
    clear_stream();
    controller_inhibit(true);
    float maximum;
    status = apply(profile, &maximum, false);
    if (status) {
        return status;
    }
    running = *profile;
    status = angle_enable_profile(p[0], profile->revision, maximum, token);
    if (status) {
        emg_resend_parameters(0, 0);
        emg_resend_parameters(1, 0);
    } else if (emg_detector_status().kind >= 2) {
        mobile_stream_configure(64, profile_board_mask, mtu);
    }
    return status;
}

static uint8_t subscribe(const uint8_t *p, unsigned mtu, uint8_t *reply, size_t *size)
{
    angle_state a = angle_snapshot();
    uint8_t mask = p[5];
    if (mask & ~127u) {
        return STATUS_INVALID;
    }
    if (!mask) {
        stop_stream();
    } else if (a.enabled && !a.automatic) {
        return STATUS_NOT_READY;
    } else if (a.enabled) {
        if (p[0] != a.profile_slot || read_u32(p + 1) != a.profile_revision) {
            return STATUS_CANCELLED;
        }
        mobile_stream_configure(mask, profile_board_mask, mtu);
    } else {
        uint8_t status = mobile_profiles_open();
        if (status) {
            return status;
        }
        const mobile_profile *profile = mobile_profile_get(p[0]);
        if (!profile || profile->revision != read_u32(p + 1)) {
            return STATUS_CANCELLED;
        }
        if (p[0] != preview_slot || preview.revision != profile->revision) {
            clear_stream();
            control_stop();
            float maximum;
            status = apply(profile, &maximum, false);
            if (status) {
                return status;
            }
            preview_slot = p[0];
            preview = *profile;
        }
        mobile_stream_configure(mask, profile_board_mask, mtu);
    }
    write_u16(&reply, mobile_stream_epoch());
    *size = 2;
    return STATUS_OK;
}

uint8_t mobile_command(uint8_t op, const uint8_t *p, size_t n, unsigned mtu, uint8_t *reply,
                       size_t *reply_size)
{
    *reply_size = 0;
    // Recording owns only acquisition. Motor mode changes require ending it first.
    if ((mobile_stream_is_recording() || sd_record_busy()) &&
        (op == 1 || op == 6 || op == 13 || op == 14)) {
        return STATUS_NOT_READY;
    }
    if (op <= 7) {
        if (op == 6 && n == 1 && p[0] == 1 && control_bluetooth() && !angle_snapshot().enabled) {
            stop_stream();
        }
        uint8_t status = control_ble_command(op, p, n);
        if (status == STATUS_OK && (op == 1 || op == 6 || op == 7)) {
            stop_stream();
        }
        return status;
    }
    if (!control_bluetooth()) {
        return STATUS_CONTROL_OWNER;
    }
    switch (op) {
    case 8: {
        if (n) {
            return STATUS_INVALID;
        }
        uint8_t status = mobile_profiles_open();
        if (!status) {
            *reply = mobile_profiles_count();
            *reply_size = 1;
        }
        return status;
    }
    case 9:
        return n == 3 ? read_profile(p, reply, reply_size) : STATUS_INVALID;
    case 10: {
        if (n != 7 || !read_u16(p + 5) || read_u16(p + 5) > MOBILE_PROFILE_BYTES) {
            return STATUS_INVALID;
        }
        upload.slot = p[0];
        upload.revision = read_u32(p + 1);
        upload.size = read_u16(p + 5);
        upload.received = 0;
        return STATUS_OK;
    }
    case 11:
        if (n <= 2 || read_u16(p) != upload.received || n - 2 > upload.size - upload.received) {
            return STATUS_INVALID;
        }
        memcpy(upload.bytes + upload.received, p + 2, n - 2);
        upload.received += n - 2;
        return STATUS_OK;
    case 12: {
        if (n || !upload.size || upload.size != upload.received) {
            return STATUS_INVALID;
        }
        uint8_t slot;
        uint32_t revision;
        uint8_t status = mobile_profiles_open();
        if (!status) {
            status = mobile_profile_save(upload.slot, upload.revision, upload.bytes, upload.size,
                                         &slot, &revision);
        }
        upload.size = upload.received = 0;
        if (status) {
            return status;
        }
        *reply++ = slot;
        write_u32(&reply, revision);
        *reply_size = 5;
        return STATUS_OK;
    }
    case 13:
        return n == 5 ? enable_auto(p, mtu) : STATUS_INVALID;
    case 14:
        return n == 6 ? subscribe(p, mtu, reply, reply_size) : STATUS_INVALID;
    case 15: {
        if (n != 14 || p[5] > 1) {
            return STATUS_INVALID;
        }
        if (!p[5]) {
            stop_stream();
            // Stop succeeded even if the completed file reports discarded events.
            // Loss and I/O failures remain visible in mode flags and file metadata.
            return sd_record_busy() ? STATUS_NOT_READY : STATUS_OK;
        }
        if (angle_snapshot().enabled || mobile_stream_mask() || sd_record_busy()) {
            return STATUS_NOT_READY;
        }
        uint8_t status = mobile_profiles_open();
        if (status) {
            return status;
        }
        const mobile_profile *profile = mobile_profile_get(p[0]);
        mobile_profile_settings settings;
        if (!profile || profile->revision != read_u32(p + 1)) {
            return STATUS_CANCELLED;
        }
        if (!mobile_profile_decode(profile->bytes, profile->size, &settings) ||
            settings.emg.board_mask != 3 || settings.emg.detector_type) {
            return STATUS_INVALID;
        }
        control_stop(); // Inhibit all motor output before applying acquisition settings.
        float maximum;
        status = apply(profile, &maximum, true);
        if (status) {
            return status;
        }
        uint64_t host_time = read_u32(p + 6) | ((uint64_t)read_u32(p + 10) << 32);
        status = sd_record_start(p[0], profile, host_time);
        if (status) {
            emg_activate(false);
            return status;
        }
        preview_slot = p[0];
        preview = *profile;
        uint64_t started = sd_record_started();
        mobile_stream_recording(true, mtu);
        uint8_t *out = reply;
        write_u16(&out, mobile_stream_epoch());
        write_u32(&out, (uint32_t)started);
        write_u32(&out, (uint32_t)(started >> 32));
        write_u32(&out, sd_record_id());
        *reply_size = 14;
        return STATUS_OK;
    }
    case 16: {
        if (n != 13 || !mobile_stream_is_recording()) {
            return STATUS_INVALID;
        }
        uint64_t time = 0, host_elapsed = read_u32(p + 5) | ((uint64_t)read_u32(p + 9) << 32);
        uint8_t status = sd_record_manual(read_u32(p), (int8_t)p[4], host_elapsed, &time);
        if (!status) {
            write_u32(&reply, (uint32_t)time);
            write_u32(&reply, (uint32_t)(time >> 32));
            *reply_size = 8;
        }
        return status;
    }
    case 17:
        if (n != 4) {
            return STATUS_INVALID;
        }
        *reply_size = 14;
        return sd_record_info(read_u32(p), reply);
    case 18:
        return n == 9 ? sd_record_download(read_u32(p), read_u32(p + 4), p[8]) : STATUS_INVALID;
    case 19: {
        if (n) {
            return STATUS_INVALID;
        }
        emg_detector_diagnostics d = emg_detector_status();
        *reply++ = d.kind;
        *reply++ = d.ready;
        write_u32(&reply, d.frames);
        write_u32(&reply, d.maximum_us);
        write_u32(&reply, d.resets);
        *reply_size = 14;
        return STATUS_OK;
    }
    case 20:
        if (n != 1 || p[0] > 1) {
            return STATUS_INVALID;
        }
        angle_set_pineapple(p[0] != 0);
        return STATUS_OK;
    default:
        return STATUS_INVALID;
    }
}

void mobile_control_state(uint8_t bytes[20])
{
    if (mobile_stream_is_recording() && (!sd_record_active() || !control_bluetooth())) {
        stop_stream();
    }
    angle_state a = angle_snapshot();
    unsigned mode = !a.enabled ? 0 : a.automatic ? 2 : 1;
    unsigned mask = mobile_stream_mask();
    if ((mode == 1 || !control_bluetooth() || (!mode && !preview_slot) ||
         (mode == 2 && preview_slot)) &&
        mask) {
        clear_stream();
        mask = 0;
    }
    unsigned active_slot = mode == 2 ? a.profile_slot : mode == 0 ? preview_slot : 0;
    const mobile_profile *shown = mode == 2 ? &running : active_slot ? &preview : NULL;
    bytes[0] = 1;
    bytes[1] = mode;
    bytes[2] = active_slot;
    bytes[3] = (a.recovering ? 1 : 0) | (a.waiting_for_fft ? 2 : 0) |
               (mobile_stream_is_recording() ? 4 : 0) | (sd_record_error() >= 2 ? 8 : 0) |
               (sd_record_dropped() ? 16 : 0) | (a.pineapple_mode ? 32 : 0);
    uint8_t *out = bytes + 4;
    write_u32(&out, shown ? shown->revision : 0);
    write_u16(&out, mobile_stream_epoch());
    *out++ = mask;
    unsigned board = profile_board_mask == 2;
    *out++ = active_slot ? (profile_board_mask == 3 ? 2 : board) : 0;
    board_config hardware = active_slot ? emg_board(board) : (board_config){0};
    write_float(&out, hardware.actual_hp);
    write_float(&out, hardware.actual_lp);
}
