#include "sensors.h"
#include "roboConifg.h"
#include "c1_protocol.h"
#include <string.h>

#if (APP_IMU_AXIS_X > 2) || (APP_IMU_AXIS_Y > 2) || (APP_IMU_AXIS_Z > 2)
#error Invalid IMU axis mapping
#endif
#if (APP_IMU_AXIS_X == APP_IMU_AXIS_Y) || (APP_IMU_AXIS_X == APP_IMU_AXIS_Z) || (APP_IMU_AXIS_Y == APP_IMU_AXIS_Z)
#error IMU axes must form a permutation
#endif
#if ((APP_IMU_SIGN_X != 1) && (APP_IMU_SIGN_X != -1)) || ((APP_IMU_SIGN_Y != 1) && (APP_IMU_SIGN_Y != -1)) || ((APP_IMU_SIGN_Z != 1) && (APP_IMU_SIGN_Z != -1))
#error IMU signs must be plus or minus one
#endif

static const uint8_t scan_descriptor[7] = {0xA5,0x5A,5,0,0,0x40,0x81};

static uint16_t Angle(const uint8_t *b)
{ return C1_AngleQ6(b); }

static int NodeValid(const uint8_t *b)
{
    return C1_StandardValid(b);
}

static int Forward(uint16_t previous, const uint8_t *b)
{
    uint16_t a = Angle(b);
    if (b[0] & 1U) return 1;
    return (uint16_t)((a + 23040U - previous) % 23040U) <= 5760U;
}

static void ClearWorking(LidarParser *p)
{
    memset(p->working_mm, 0, sizeof(p->working_mm));
    p->working_valid = 0;
}

void Lidar_ResetStream(LidarParser *p)
{
    if (p->have_scan) ++p->partial_scans;
    p->count = p->locked = p->have_scan = p->descriptor_pos = 0;
    p->waiting_descriptor = 0;
    ClearWorking(p);
}

void Lidar_BeginScan(LidarParser *p)
{
    Lidar_ResetStream(p);
    p->waiting_descriptor = 1;
}

void Lidar_Init(LidarParser *p)
{
    memset(p, 0, sizeof(*p));
    p->waiting_descriptor = 1;
}

static void Node(LidarParser *p, const uint8_t *b, uint32_t now)
{
    uint16_t angle = Angle(b);
    uint16_t distance_q2 = C1_DistanceQ2(b);
    uint16_t bin, mm;
    uint32_t duration;
    ++p->raw_points;
    p->previous_angle = angle;
    if (b[0] & 1U) {
        ++p->scan_starts;
        if (p->have_scan && p->working_valid) {
            memcpy(p->latest.distance_mm, p->working_mm, sizeof(p->working_mm));
            p->latest.scan_id = (uint16_t)p->scan_starts - 1U;
            p->latest.valid_bins = p->working_valid;
            duration = (now - p->scan_start_us) / 1000U;
            p->latest.duration_ms = (uint16_t)(duration > 65535U ? 65535U : duration);
            p->latest.timestamp_us = now;
            p->latest.generation = ++p->generation;
        }
        ClearWorking(p);
        p->scan_start_us = now;
        p->have_scan = 1;
    }
    if ((b[0] >> 2) < APP_LIDAR_MIN_QUALITY ||
        distance_q2 < APP_LIDAR_MIN_MM * 4U ||
        distance_q2 > APP_LIDAR_MAX_MM * 4U) {
        ++p->filtered_points;
        return;
    }
    ++p->valid_points;
    if (!p->have_scan) return;
    bin = (uint16_t)((uint32_t)angle * SENSOR_SCAN_BINS / 23040U);
    mm = (uint16_t)((distance_q2 + 2U) / 4U);
    if (!p->working_mm[bin]) {
        ++p->working_valid;
        p->working_mm[bin] = mm;
    } else if (mm < p->working_mm[bin]) {
        p->working_mm[bin] = mm;
    }
}

void Lidar_Feed(LidarParser *p, const uint8_t *data, uint32_t len, uint32_t now)
{
    uint32_t i;
    for (i = 0; i < len; ++i) {
        ++p->bytes;
        if (p->waiting_descriptor) {
            if (data[i] == scan_descriptor[p->descriptor_pos]) {
                if (++p->descriptor_pos == sizeof(scan_descriptor)) {
                    p->waiting_descriptor = p->descriptor_pos = 0;
                    ++p->descriptors;
                }
            } else {
                p->resync_bytes += p->descriptor_pos + 1U;
                p->descriptor_pos = (uint8_t)(data[i] == scan_descriptor[0]);
                if (p->descriptor_pos) --p->resync_bytes;
            }
            continue;
        }
        p->candidate[p->count++] = data[i];
        if (p->locked && p->count == 5U) {
            if (NodeValid(p->candidate) && Forward(p->previous_angle, p->candidate)) {
                Node(p, p->candidate, now);
                p->count = 0;
            } else {
                p->locked = 0;
                ++p->sync_losses;
                if (p->have_scan) ++p->partial_scans;
                p->have_scan = 0;
                ClearWorking(p);
            }
        }
        if (!p->locked && p->count == sizeof(p->candidate)) {
            if (NodeValid(p->candidate) && NodeValid(p->candidate + 5) &&
                NodeValid(p->candidate + 10) &&
                Forward(Angle(p->candidate), p->candidate + 5) &&
                Forward(Angle(p->candidate + 5), p->candidate + 10)) {
                Node(p, p->candidate, now);
                Node(p, p->candidate + 5, now);
                Node(p, p->candidate + 10, now);
                p->count = 0;
                p->locked = 1;
            } else {
                memmove(p->candidate, p->candidate + 1, sizeof(p->candidate) - 1U);
                --p->count;
                ++p->resync_bytes;
            }
        }
    }
}

static int32_t SignedBE(const uint8_t *b)
{
    uint32_t u = ((uint32_t)b[0] << 8) | b[1];
    return u < 32768U ? (int32_t)u : (int32_t)u - 65536;
}

static float AbsF(float x) { return x < 0.0f ? -x : x; }

static int16_t Scaled(float x)
{
    if (x > 32767.0f) return 32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)(x < 0.0f ? x - 0.5f : x + 0.5f);
}

static void ResetCalibration(IMU_Math *m)
{
    m->cal_count = 0;
    memset(m->cal_mean, 0, sizeof(m->cal_mean));
    memset(m->cal_m2, 0, sizeof(m->cal_m2));
}

void IMU_MathCalibrate(IMU_Math *m)
{
    ResetCalibration(m);
    m->calibrated = m->integrate_ready = 0;
    m->status &= (uint16_t)~IMU_STATUS_CALIBRATED;
    m->status |= IMU_STATUS_CALIBRATING;
}

void IMU_MathInit(IMU_Math *m)
{
    memset(m, 0, sizeof(*m));
    m->status = IMU_STATUS_STALE;
    IMU_MathCalibrate(m);
}

void IMU_MathGap(IMU_Math *m)
{
    m->integrate_ready = 0;
    m->status |= IMU_STATUS_GAP;
    ++m->gaps;
    if (!m->calibrated) ResetCalibration(m);
}

void IMU_MathZero(IMU_Math *m)
{
    m->heading_deg = 0.0f;
    m->heading_mdeg = 0;
    m->integrate_ready = 0;
    m->status &= (uint16_t)~IMU_STATUS_GAP;
}

uint16_t IMU_MathStatus(const IMU_Math *m, uint32_t now)
{
    uint16_t s = m->status;
    if (!m->have_sample || now - m->timestamp_us > APP_IMU_STALE_US)
        s |= IMU_STATUS_STALE;
    else s &= (uint16_t)~IMU_STATUS_STALE;
    return s;
}

void IMU_MathFeed(IMU_Math *m, const uint8_t data[15], uint32_t now)
{
    static const uint8_t axes[3] = {APP_IMU_AXIS_X,APP_IMU_AXIS_Y,APP_IMU_AXIS_Z};
    static const int8_t signs[3] = {APP_IMU_SIGN_X,APP_IMU_SIGN_Y,APP_IMU_SIGN_Z};
    float norm = 0.0f, delta, variance, corrected;
    int32_t acc, gyro;
    uint32_t dt = now - m->timestamp_us, i;
    uint8_t stationary = 1;
    if (!(data[0] & 1U)) { ++m->duplicates; return; }
    ++m->fresh_samples;
    ++m->sample_seq;
    if (m->have_sample && dt > APP_IMU_MAX_GAP_US) IMU_MathGap(m);
    m->have_sample = 1;
    m->timestamp_us = now;
    m->status &= (uint16_t)~(IMU_STATUS_STALE | IMU_STATUS_TILTED | IMU_STATUS_SATURATED);
    for (i = 0; i < 3U; ++i) {
        acc = SignedBE(data + 1U + 2U * axes[i]) * signs[i];
        gyro = SignedBE(data + 9U + 2U * axes[i]) * signs[i];
        m->accel_g[i] = (float)acc / 16384.0f;
        m->gyro_dps[i] = (float)gyro / 65.5f;
        m->accel_mg[i] = Scaled(m->accel_g[i] * 1000.0f);
        norm += m->accel_g[i] * m->accel_g[i];
        if (AbsF(m->gyro_dps[i]) > APP_IMU_CAL_GYRO_MAX_DPS) stationary = 0;
        if (acc <= -32760 || acc >= 32760 || gyro <= -32760 || gyro >= 32760)
            m->status |= IMU_STATUS_SATURATED;
    }
    if (norm < APP_IMU_CAL_ACCEL_MIN_G2 || norm > APP_IMU_CAL_ACCEL_MAX_G2)
        stationary = 0;
    if (m->accel_g[2] * m->accel_g[2] < norm * 0.75f)
        m->status |= IMU_STATUS_TILTED;
    if (!m->calibrated) {
        if (!stationary) {
            if (m->cal_count) ++m->motion_resets;
            ResetCalibration(m);
        } else {
            ++m->cal_count;
            for (i = 0; i < 3U; ++i) {
                delta = m->gyro_dps[i] - m->cal_mean[i];
                m->cal_mean[i] += delta / (float)m->cal_count;
                m->cal_m2[i] += delta * (m->gyro_dps[i] - m->cal_mean[i]);
                if (m->cal_count > 1U) {
                    variance = m->cal_m2[i] / (float)(m->cal_count - 1U);
                    if (variance > APP_IMU_CAL_GYRO_VAR_MAX) stationary = 0;
                }
            }
            if (!stationary) {
                ++m->motion_resets;
                ResetCalibration(m);
            } else if (m->cal_count >= APP_IMU_CAL_SAMPLES) {
                memcpy(m->bias_dps, m->cal_mean, sizeof(m->bias_dps));
                m->calibrated = 1;
                m->status &= (uint16_t)~IMU_STATUS_CALIBRATING;
                m->status |= IMU_STATUS_CALIBRATED;
            }
        }
    }
    for (i = 0; i < 3U; ++i) {
        corrected = m->gyro_dps[i] - (m->calibrated ? m->bias_dps[i] : 0.0f);
        m->gyro_dps10[i] = Scaled(corrected * 10.0f);
    }
    corrected = m->gyro_dps[2] - m->bias_dps[2];
    if (m->calibrated && !(m->status & (IMU_STATUS_SATURATED | IMU_STATUS_TILTED))) {
        if (m->integrate_ready && dt > 0U && dt <= APP_IMU_MAX_GAP_US) {
            m->heading_deg += (m->previous_rate + corrected) * 0.5f * ((float)dt / 1000000.0f);
            if (m->heading_deg >= 180.0f) m->heading_deg -= 360.0f;
            if (m->heading_deg < -180.0f) m->heading_deg += 360.0f;
        }
        m->previous_rate = corrected;
        m->integrate_ready = 1;
    } else {
        if (m->calibrated && m->integrate_ready) IMU_MathGap(m);
        m->integrate_ready = 0;
    }
    m->heading_mdeg = (int32_t)(m->heading_deg * 1000.0f);
}
