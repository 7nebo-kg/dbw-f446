#include "dbw.h"

enum {
    ADC_MIN = 100, ADC_MAX = 3995, REF_MIN = 2550, REF_MAX = 3100,
    MAX_TRAVEL_ERROR = 125, MAX_IDLE_ERROR = 40, MAX_PAIR_ERROR = 75, TRACK_TIMEOUT_MS = 180,
    ARM_PEDAL_MAX = 30, ARM_TPS_MAX = 150, ARM_TARGET_MAX = 20, HEALTHY_MS = 100,
    CAL_TIMEOUT_MS = 1400, CAL_STABLE_MS = 45, CAL_DUTY = 220
};

static int32_t clamp(int32_t value, int32_t low, int32_t high)
{
    return value < low ? low : (value > high ? high : value);
}

static int magnitude(int value)
{
    return value < 0 ? -value : value;
}

static bool pedal_at_rest(const Dbw *dbw)
{
    return dbw->position[0] <= ARM_PEDAL_MAX && dbw->position[1] <= ARM_PEDAL_MAX;
}

static void stop(Dbw *dbw)
{
    dbw->duty = 0;
    dbw->target = 0;
    dbw->integral = 0;
    dbw->velocity = 0;
    dbw->track_ms = 0;
    dbw->powered = false;
}

void dbw_trip(Dbw *dbw, uint32_t fault)
{
    stop(dbw);
    dbw->fault |= fault;
    dbw->state = DBW_FAULT;
    dbw->saw_off = false;
}

void dbw_install(Dbw *dbw, const DbwConfig *cfg, uint8_t flags)
{
    stop(dbw);
    dbw->cfg = *cfg;
    dbw->committed = true;
    dbw->calibration = flags;
    dbw->dirty = false;
    dbw->saw_off = false;
    dbw->healthy_ms = 0;
    dbw->can = (DbwCan){0};
}

static uint32_t evaluate_pair(Dbw *dbw, const DbwInputs *in, unsigned first)
{
    uint32_t range = first == 0 ? DBW_F_APP_RANGE : DBW_F_TPS_RANGE;
    uint32_t pair = first == 0 ? DBW_F_APP_PAIR : DBW_F_TPS_PAIR;
    uint32_t faults = 0;
    int position[2] = {0};
    bool calibrated_range = dbw_tracks_valid(dbw->cfg.sensor + first);
    for (unsigned i = 0; i < 2; ++i) {
        unsigned channel = first + i;
        int raw = in->raw[channel];
        if (raw < ADC_MIN || raw > ADC_MAX) {
            faults |= range;
        }
        if (calibrated_range) {
            DbwTrack track = dbw->cfg.sensor[channel];
            position[i] = (raw - track.zero) * DBW_SCALE / ((int)track.full - track.zero);
            if (position[i] < -100 || position[i] > 1100) {
                faults |= range;
            }
        }
        dbw->position[channel] = (uint16_t)clamp(position[i], 0, DBW_SCALE);
    }
    if (magnitude(position[0] - position[1]) > MAX_PAIR_ERROR) {
        faults |= pair;
    }
    return faults;
}

static void update_stability(Dbw *dbw, const DbwInputs *in)
{
    bool reset = !in->adc_ok;
    for (unsigned i = 0; i < 4; ++i) {
        reset |= magnitude((int)in->raw[i] - dbw->stable[i]) > 10;
    }
    if (reset) {
        dbw->stable_ms = 0;
        for (unsigned i = 0; i < 4; ++i) {
            dbw->stable[i] = in->raw[i];
        }
    } else if (dbw->stable_ms < HEALTHY_MS) {
        ++dbw->stable_ms;
    }
}

bool dbw_capture_allowed(const Dbw *dbw, const DbwInputs *in)
{
    if (dbw->state != DBW_OFF || in->run || !in->bench || !in->adc_ok ||
        in->reference[0] < REF_MIN || in->reference[0] > REF_MAX ||
        in->reference[1] < REF_MIN || in->reference[1] > REF_MAX ||
        dbw->stable_ms < HEALTHY_MS) {
        return false;
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (in->raw[i] < 180 || in->raw[i] > 3915 ||
            magnitude((int)in->raw[i] - dbw->stable[i]) > 10) {
            return false;
        }
    }
    return true;
}

bool dbw_start_calibration(Dbw *dbw, const DbwInputs *in)
{
    if (!dbw->motor_image || !dbw_capture_allowed(dbw, in) || !in->permit || !in->brake_released ||
        !dbw->committed || dbw->dirty || !(dbw->calibration & DBW_CAL_APP) ||
        dbw->healthy_ms < HEALTHY_MS || dbw->observed || !pedal_at_rest(dbw)) {
        return false;
    }
    dbw->cal_result = false;
    dbw->calibrated = dbw->cfg;
    dbw->state = DBW_CAL_CLOSE;
    dbw->cal_age = 0;
    dbw->cal_stable = 0;
    dbw->cal_origin = dbw->throttle;
    dbw->cal_raw[0] = in->raw[2];
    dbw->cal_raw[1] = in->raw[3];
    return true;
}

static void calibrate(Dbw *dbw, const DbwInputs *in)
{
    bool opening = dbw->state == DBW_CAL_OPEN;
    int progress = (int)dbw->throttle - dbw->cal_origin;
    if (!in->bench || in->run || !pedal_at_rest(dbw) ||
        ++dbw->cal_age > CAL_TIMEOUT_MS || (opening ? progress < -45 : progress > 45)) {
        dbw_trip(dbw, DBW_F_CAL);
        return;
    }
    dbw->powered = true;
    dbw->duty = opening ? CAL_DUTY : -CAL_DUTY;
    if (magnitude((int)in->raw[2] - dbw->cal_raw[0]) > 8 ||
        magnitude((int)in->raw[3] - dbw->cal_raw[1]) > 8) {
        dbw->cal_raw[0] = in->raw[2];
        dbw->cal_raw[1] = in->raw[3];
        dbw->cal_stable = 0;
    }
    bool near_end = opening ?
        (dbw->position[2] >= 950 && dbw->position[3] >= 950 && progress >= 850) :
        (dbw->position[2] <= 50 && dbw->position[3] <= 50);
    if (!near_end) {
        dbw->cal_stable = 0;
        return;
    }
    if (++dbw->cal_stable < CAL_STABLE_MS || dbw->cal_age < 70) {
        return;
    }
    if (!opening) {
        for (unsigned i = 0; i < 2; ++i) {
            dbw->calibrated.sensor[2 + i].zero = in->raw[2 + i];
        }
        dbw->state = DBW_CAL_OPEN;
        dbw->cal_origin = dbw->throttle;
        dbw->cal_age = 0;
        dbw->cal_stable = 0;
        return;
    }
    for (unsigned i = 0; i < 2; ++i) {
        dbw->calibrated.sensor[2 + i].full = in->raw[2 + i];
    }
    if (!dbw_config_valid(&dbw->calibrated)) {
        dbw_trip(dbw, DBW_F_CAL);
        return;
    }
    stop(dbw);
    dbw->cal_result = true;
    dbw->dirty = true;
    dbw->state = DBW_OFF;
    dbw->saw_off = false;
}

static void regulate(Dbw *dbw, uint16_t wanted)
{
    /* 1 ms tick. Gains use Q10. Derivative acts on measured position. */
    uint16_t last_target = dbw->target;
    uint16_t rising = (uint16_t)(last_target + 3u);
    dbw->target = wanted < rising ? wanted : rising;
    if (wanted < last_target) {
        dbw->integral = 0;
    }
    int error = (int)dbw->target - dbw->throttle;
    int delta = (int)dbw->throttle - dbw->previous_tps;
    dbw->previous_tps = (int16_t)dbw->throttle;
    dbw->velocity += (delta * 256 - dbw->velocity) / 4;
    int32_t limit = (int32_t)dbw->cfg.duty_limit * 1024;
    int32_t proposed = clamp(dbw->integral + error * dbw->cfg.ki, -limit, limit);
    int32_t pd = error * dbw->cfg.kp - dbw->velocity * dbw->cfg.kd / 256;
    int32_t sum = pd + proposed;
    if ((sum >= -limit && sum <= limit) ||
        (sum > limit && error < 0) || (sum < -limit && error > 0)) {
        dbw->integral = proposed;
    }
    int32_t duty = clamp((pd + dbw->integral) / 1024,
                         -dbw->cfg.duty_limit, dbw->cfg.duty_limit);
    if ((duty > 0 && (dbw->position[2] >= dbw->cfg.target_limit ||
                     dbw->position[3] >= dbw->cfg.target_limit || wanted == 0)) ||
        (duty < 0 && (dbw->position[2] <= 5 || dbw->position[3] <= 5))) {
        duty = 0;
        dbw->integral = 0;
    }
    dbw->duty = (int16_t)duty;
    dbw->powered = true;
    int tolerance = wanted == 0 ? MAX_IDLE_ERROR : MAX_TRAVEL_ERROR;
    if (magnitude(error) <= tolerance) {
        dbw->track_ms = 0;
    } else if (++dbw->track_ms >= TRACK_TIMEOUT_MS) {
        dbw_trip(dbw, DBW_F_TRACK);
    }
}

void dbw_tick(Dbw *dbw, const DbwInputs *in, uint32_t now)
{
    update_stability(dbw, in);
    uint32_t fault = evaluate_pair(dbw, in, 0) | evaluate_pair(dbw, in, 2);
    dbw->pedal = dbw->position[0] < dbw->position[1] ? dbw->position[0] : dbw->position[1];
    dbw->throttle = (uint16_t)((dbw->position[2] + dbw->position[3] + 1u) / 2u);
    if (!in->adc_ok) {
        fault |= DBW_F_ADC;
    }
    if (in->reference[0] < REF_MIN || in->reference[0] > REF_MAX ||
        in->reference[1] < REF_MIN || in->reference[1] > REF_MAX) {
        fault |= DBW_F_REF;
    }
    if (in->current < 150 || in->current > 3900 ||
        (dbw->committed && in->current >= dbw->cfg.current_limit)) {
        fault |= DBW_F_CURRENT;
    }
    if (in->bridge_fault) {
        fault |= DBW_F_DRIVER;
    }
    dbw->observed = fault;
    if (fault) {
        dbw->healthy_ms = 0;
    } else if (dbw->healthy_ms < HEALTHY_MS) {
        ++dbw->healthy_ms;
    }
    if (dbw->state == DBW_RUN && !in->run) {
        dbw->state = DBW_OFF;
        dbw->saw_off = !in->bench;
        stop(dbw);
        return;
    }
    bool live = dbw->state == DBW_RUN || dbw->state == DBW_CAL_CLOSE ||
                dbw->state == DBW_CAL_OPEN;
    bool permitted = in->permit && in->brake_released;
    bool can_ready = dbw_can_ready(&dbw->can, now) && !in->can_fault;
    if (live) {
        if (!permitted) {
            fault |= DBW_F_PERMIT;
        }
        if (dbw->state == DBW_RUN && dbw->cfg.mode == 1 && !can_ready) {
            fault |= DBW_F_CAN;
        }
        if (fault) {
            dbw_trip(dbw, fault);
            return;
        }
    }
    if (dbw->state == DBW_FAULT) {
        return;
    }
    if (dbw->state == DBW_CAL_CLOSE || dbw->state == DBW_CAL_OPEN) {
        calibrate(dbw, in);
        return;
    }
    if (!in->run) {
        dbw->saw_off = !in->bench;
        dbw->state = DBW_OFF;
        stop(dbw);
        return;
    }
    if (dbw->state == DBW_OFF) {
        bool had_off = dbw->saw_off;
        dbw->saw_off = false;
        if (!had_off || !dbw->motor_image || !permitted || in->bench || !dbw->committed || dbw->dirty ||
            dbw->calibration != (DBW_CAL_APP | DBW_CAL_TPS) || fault ||
            dbw->healthy_ms < HEALTHY_MS || !pedal_at_rest(dbw) ||
            dbw->position[2] > ARM_TPS_MAX || dbw->position[3] > ARM_TPS_MAX ||
            (dbw->cfg.mode == 1 && (!can_ready || dbw->can.target > ARM_TARGET_MAX))) {
            return;
        }
        dbw->target = dbw->throttle;
        dbw->previous_tps = (int16_t)dbw->throttle;
        dbw->state = DBW_RUN;
    }
    if (in->bench) {
        dbw_trip(dbw, DBW_F_PERMIT);
        return;
    }
    uint16_t wanted = dbw_curve(&dbw->cfg, dbw->pedal);
    if (dbw->cfg.mode == 1 && dbw->can.target < wanted) {
        wanted = dbw->can.target;
    }
    regulate(dbw, wanted);
}
