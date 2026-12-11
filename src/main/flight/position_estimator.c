/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "platform.h"

#include "build/build_config.h"
#include "build/debug.h"

#include "common/float_bits.h"
#include "common/maths.h"
#include "common/vector.h"

#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/position_estimator.h"
#include "flight/position_filter.h"
#include "flight/position_history.h"
#include "flight/position.h"

#include "sensors/acceleration.h"
#include "sensors/sensors.h"
#include "sensors/gyro.h"
#include "telemetry/mavlink_time.h"

#ifdef USE_BARO
#include "sensors/barometer.h"
#endif

#ifdef USE_RANGEFINDER
#include "sensors/rangefinder.h"
#endif

#ifdef USE_OPTICALFLOW
#include "sensors/opticalflow.h"
#endif

#ifdef USE_GPS
#include "io/gps.h"
#endif

#if defined(USE_POSITION_HOLD)
#include "pg/autopilot.h"
#endif
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
#include "pg/pos_hold.h"
#endif

// Accelerometer process noise in (cm/s^2)^2.
// Accounts for vibration, bias drift, attitude errors.
// Higher = less trust in accel dead-reckoning, more reliance on sensor corrections.
#define Q_ACCEL_XY          50000.0f
#define Q_ACCEL_Z           20000.0f // lower value favours faster acc changes, 700.0f is too low

// Initial covariance values
#define INITIAL_POS_VAR     10000.0f    // cm^2  (1m uncertainty)
#define INITIAL_VEL_VAR     10000.0f    // (cm/s)^2

// Measurement noise base values (R)
#define R_GPS_POS_BASE       500.0f      // cm^2 at pDOP=1.0
#define R_GPS_VEL_BASE       100.0f      // (cm/s)^2 at pDOP=1.0 //  low value to tightly track GPS but allow some acc influence
#define R_GPS_ALT_BASE     60000.0f      // cm^2 at pDOP=1.0, higher favours other sensors over GPS
#define R_BARO_ALT          1500.0f     // cm^2 lower value favours rapid baro changes
#define R_RANGEFINDER_ALT    100.0f     // cm^2
#define R_OPTICALFLOW_VEL    400.0f     // (cm/s)^2 at max quality

#define GRAVITY_CMSS        980.665f

#define GPS_DOP_SCALE       0.01f
#define GPS_DOP_UNKNOWN_R_SCALE 100.0f  // Treat unknown DOP as 10x stddev, 100x variance

// Timeout: if no measurement for this long, mark invalid
#define MEASUREMENT_TIMEOUT_US  2000000  // 2 seconds

#define RANGEFINDER_MIN_ALT_CM  10

#ifdef USE_RANGEFINDER
// Valid rangefinder sample for Z fusion and optical-flow scaling (driver returns cm).
static bool rangefinderSampleAltitudeCm(float *altCm, float maxRangeCm)
{
    if (!sensors(SENSOR_RANGEFINDER) || !rangefinderIsHealthy()) {
        return false;
    }
    const float alt = rangefinderGetLatestAltitude();
    if (alt < RANGEFINDER_MIN_ALT_CM || alt > maxRangeCm) {
        return false;
    }
    *altCm = alt;
    return true;
}
#endif

// True while armed if horizontal fusion should run (POS_HOLD, rescue, GPS, and/or optical flow).
static bool positionEstimatorWantXYFusion(void)
{
    if (!ARMING_FLAG(ARMED)) {
        return false;
    }

#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    if (FLIGHT_MODE(POS_HOLD_MODE)) {
        return true;
    }
#endif

#ifdef USE_GPS_RESCUE
    if (FLIGHT_MODE(GPS_RESCUE_MODE)) {
        return true;
    }
#endif

#ifdef USE_GPS
    if (sensors(SENSOR_GPS) && STATE(GPS_FIX)) {
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
        if (posHoldConfig()->positionSource != POSHOLD_SOURCE_OPTICALFLOW_ONLY) {
            return true;
        }
#else
        return true;
#endif
    }
#endif

#if defined(USE_OPTICALFLOW) && defined(USE_RANGEFINDER)
    if (sensors(SENSOR_OPTICALFLOW) && sensors(SENSOR_RANGEFINDER) &&
        isOpticalflowHealthy() && rangefinderIsHealthy()) {
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
        if (posHoldConfig()->positionSource != POSHOLD_SOURCE_GPS_ONLY) {
            return true;
        }
#else
        return true;
#endif
    }
#endif

    return false;
}

#define CROSS_CAL_ALPHA 0.0001f
#define ANCHOR_MAX_AGE_US 500000
#define IMU_MAX_GAP_US 50000
#define OBSERVATION_QUEUE_SIZE 128
#define GPS_WEEK_MS 604800000

typedef enum {
    OBS_GPS_POSITION,
    OBS_GPS_VELOCITY,
    OBS_BARO,
    OBS_RANGEFINDER,
    OBS_FLOW,
} observationKind_e;

typedef struct positionObservation_s {
    uint64_t sampleTimeUs;
    uint64_t receivedTimeUs;
    union {
        gpsLocation_t llh;
        vector3_t value;
    };
    float varianceXY;
    float varianceZ; // Zero means the component is unavailable.
    uint32_t receiverTowMs;
    observationKind_e kind;
    uint16_t xyGeneration, zGeneration;
} positionObservation_t;

static positionObservation_t observations[OBSERVATION_QUEUE_SIZE];
static uint8_t observationHead;
static positionImuHistory_t imuHistory;
static positionEstimatorTiming_t timing;

static positionKalman_t kfEast, kfNorth, kfUp;
static positionEstimate3d_t estimate;
static fcStateSnapshot_t snapshot;
static uint32_t stateSequence;
static uint32_t resetCounter;
static uint64_t xyResetTimeUs, zResetTimeUs;
static uint16_t xyGeneration, zGeneration;
static uint64_t xyObservationTimeUs, zObservationTimeUs;
#if defined(USE_BARO) || defined(USE_GPS) || defined(USE_RANGEFINDER)
static uint64_t anchorTimeUs;
#endif
static bool xyObservationSeen, zObservationSeen, anchorSeen;
static bool timelineStarted;
static bool xyEnabled;
static bool estimatorInitialized;
static float qaccelXY = Q_ACCEL_XY;
static uint32_t sourceFlags;
static timeUs_t lastAccelTimeUs;
static bool accelSeen;
static bool positionImuPending;

static uint16_t delayMs, gpsPositionDelayMs, gpsVelocityDelayMs;
static uint8_t configuredAltitudeSource, configuredPositionSource, configuredGpsProvider;

#ifdef USE_GPS
static gpsLocation_t armLocationGps;
static bool gpsArmLocationSet;
static float gpsAltOffsetCm;
static bool gpsAltOffsetSet;
static float longitudeScale;
static positionEstimatorGpsTiming_t gpsPositionFused, gpsVelocityFused;

// A 10 Hz receiver contributes five epochs over 0.4 s. Decimate faster
// receivers and drop old points so that both the slope and its lag stay bounded.
#define ACC_WEIGHT_WINDOW_SIZE 5
#define ACC_WEIGHT_MIN_STEP_US 50000U
#define ACC_WEIGHT_MAX_STEP_US 250000U
#define ACC_WEIGHT_MIN_SPAN_US 200000U
#define ACC_WEIGHT_MAX_SPAN_US 500000U
typedef struct {
    uint32_t timeUs; // Relative receiver clock, or the boot clock if no receiver epoch is available
    int16_t north, east; // cm/s
    float quality;
} horizontalVelocitySample_t;

static struct {
    horizontalVelocitySample_t samples[ACC_WEIGHT_WINDOW_SIZE];
    unsigned count;
    uint32_t receivedUs, towMs;
    float northAccel, eastAccel; // cm/s^2, per-epoch least-squares slope
    float fitQuality, suppression;
    uint32_t lastReadUs;
    float weight;
} attitudeMotion;
#endif

#ifdef USE_BARO
static float baroAltOffsetCm;
static bool baroOffsetSet;
#endif

#ifdef USE_RANGEFINDER
static float rangefinderAltOffsetCm;
static bool rangefinderOffsetSet;
#endif

static uint64_t estimatorTimeUs(void)
{
    return mavlinkTimeUs((uint32_t)micros());
}

const positionEstimatorTiming_t *positionEstimatorGetTiming(void)
{
    return &timing;
}

static void stateReset(void)
{
    ++resetCounter;
    snapshot.resetCounter = resetCounter;
    snapshot.present = false;
    snapshot.xyValid = estimate.isValidXY;
    snapshot.zValid = estimate.isValidZ;
    if (!xyObservationSeen) {
        snapshot.xyObservationAgeUs = UINT32_MAX;
    }
    if (!zObservationSeen) {
        snapshot.zObservationAgeUs = UINT32_MAX;
    }
}

static uint32_t observationAge(bool seen, uint64_t last)
{
    if (!seen || timing.outputTimeUs < last) {
        return UINT32_MAX;
    }
    const uint64_t age = timing.outputTimeUs - last;
    return age >= UINT32_MAX ? UINT32_MAX : (uint32_t)age;
}

static void captureState(const positionImuSample_t *imu, const positionKalman_t *east,
                         const positionKalman_t *north, const positionKalman_t *up)
{
    const positionEstimate3d_t *state = positionEstimatorGetEstimate();
    snapshot.timeUs = imu->timeUs;
    snapshot.sequence = ++stateSequence;
    snapshot.resetCounter = resetCounter;
    const positionKalman_t *filters[] = { east, north, up };
    for (unsigned i = 0; i < 3; ++i) {
        snapshot.position[i] = state->position.v[i] * 0.01f;
        snapshot.velocity[i] = state->velocity.v[i] * 0.01f;
        snapshot.positionVariance[i] = kalmanGetPositionVariance(filters[i]) * 0.0001f;
        snapshot.velocityVariance[i] = kalmanGetVelocityVariance(filters[i]) * 0.0001f;
        snapshot.bodyRates[i] = imu->gyroBody.v[i];
    }
    for (unsigned i = 0; i < 4; ++i) {
        snapshot.quaternion[i] = imu->attitude.v[i];
    }
    snapshot.trustXY = state->trustXY;
    snapshot.trustZ = state->trustZ;
    snapshot.xyEnabled = xyEnabled;
    snapshot.xyValid = state->isValidXY;
    snapshot.zValid = state->isValidZ;
    snapshot.headingValid = imu->headingValid;
    snapshot.magHeadingFresh = imu->magHeadingFresh;
    snapshot.armed = ARMING_FLAG(ARMED);
    snapshot.gpsFix = STATE(GPS_FIX);
#ifdef USE_GPS
    snapshot.xyOriginValid = gpsArmLocationSet;
    snapshot.gpsZOriginValid = gpsAltOffsetSet;
    snapshot.originLatitude = gpsArmLocationSet ? armLocationGps.lat : 0;
    snapshot.originLongitude = gpsArmLocationSet ? armLocationGps.lon : 0;
    snapshot.longitudeScale = getGpsCosLat();
    snapshot.gpsAltitudeOffsetCm = gpsAltOffsetSet ? gpsAltOffsetCm : 0;
    // The base GPS solution exposes a fix flag, not receiver RTK/2D type.
    snapshot.gpsFixType = !sensors(SENSOR_GPS) ? 0 : (STATE(GPS_FIX) ? 3 : 1);
#else
    snapshot.gpsFixType = 0;
#endif
    snapshot.xyObservationAgeUs = observationAge(xyObservationSeen, xyObservationTimeUs);
    snapshot.zObservationAgeUs = observationAge(zObservationSeen, zObservationTimeUs);
    snapshot.sourceFlags = sourceFlags;
    snapshot.present = true;
}

const fcStateSnapshot_t *positionEstimatorGetSnapshot(void)
{
    return &snapshot;
}


// Compute earth-frame linear acceleration from IMU (gravity removed), in cm/s^2 ENU
#if defined(USE_ACC) || defined(UNIT_TEST)
static vector3_t accelBodyG(void)
{
    const float scale = acc.dev.acc_1G_rec;
    return (vector3_t){{acc.accADC.x * scale, acc.accADC.y * scale, acc.accADC.z * scale}};
}

static vector3_t linearAccelENU(const vector3_t *body)
{
    // rMat rotates body -> NWU. Convert to ENU and remove gravity.
    vector3_t nwu;
    matrixVectorMul(&nwu, &rMat, body);
    return (vector3_t){{-nwu.v[NWU_W] * GRAVITY_CMSS, nwu.v[NWU_N] * GRAVITY_CMSS,
                          (nwu.v[NWU_U] - 1.0f) * GRAVITY_CMSS}};
}

#ifdef UNIT_TEST
void getLinearAccelENU(float *east, float *north, float *up)
{
    const vector3_t body = accelBodyG();
    const vector3_t enu = linearAccelENU(&body);
    *east = enu.v[ENU_E];
    *north = enu.v[ENU_N];
    *up = enu.v[ENU_U];
}
#endif
#endif

#ifdef USE_GPS
// DOP is stored * 100. Positive values below 100 are valid; zero means unavailable.
static float gpsR(float baseR, uint16_t dop)
{
    if (dop == 0) {
        return baseR * GPS_DOP_UNKNOWN_R_SCALE;
    }

    const float dopScale = dop * GPS_DOP_SCALE;
    return baseR * dopScale * dopScale;
}

static uint16_t gpsDopOrFallback(uint16_t preferredDop, uint16_t fallbackDop)
{
    return (preferredDop != 0) ? preferredDop : fallbackDop;
}
#endif

#if defined(USE_OPTICALFLOW) && defined(USE_RANGEFINDER)
static float opticalFlowR(int16_t quality)
{
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    const int minQuality = posHoldConfig()->opticalflowQualityMin;
#else
    const int minQuality = 30;
#endif
    if (quality <= minQuality) {
        return -1.0f;  // signal: do not use
    }
    // Scale R inversely with quality: better quality = lower noise
    const float qualityNorm = constrainf((float)(quality - minQuality) / (100.0f - minQuality), 0.01f, 1.0f);
    return R_OPTICALFLOW_VEL / qualityNorm;
}
#endif

static uint8_t positionSource(void)
{
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    return posHoldConfig()->positionSource;
#else
    return 0;
#endif
}

static uint8_t gpsProvider(void)
{
#ifdef USE_GPS
    return gpsConfig()->provider;
#else
    return 0;
#endif
}

static void readTimingConfig(void)
{
    const positionConfig_t *config = positionConfig();
    delayMs = config->estimator_delay_max_ms;
    gpsPositionDelayMs = config->gps_pos_delay_ms;
    gpsVelocityDelayMs = config->gps_vel_delay_ms;
    configuredAltitudeSource = config->altitude_source;
    configuredPositionSource = positionSource();
    configuredGpsProvider = gpsProvider();
    timing.delayConfigValid = positionDelayConfigValid(config);
}

static void resetTimeline(void)
{
#ifdef USE_GPS
    attitudeMotion.count = 0;
    attitudeMotion.weight = 1.0f;
    attitudeMotion.lastReadUs = (uint32_t)micros();
#endif
    positionImuHistoryReset(&imuHistory);
    positionImuPending = false;
    timing.imuCount = 0;
    timing.observationCount = 0;
    timing.fusionTimeUs = 0;
    timelineStarted = false;
    observationHead = 0;
    xyResetTimeUs = zResetTimeUs = 0;
    xyObservationSeen = zObservationSeen = anchorSeen = false;
    estimate.isValidXY = estimate.isValidZ = false;
    // Keep the last position and coordinate origins across a timing fault.
    // Velocity and covariance have to be re-established by fresh observations.
    kalmanInit(&kfEast, estimate.position.v[ENU_E], 0, INITIAL_POS_VAR, INITIAL_VEL_VAR, qaccelXY);
    kalmanInit(&kfNorth, estimate.position.v[ENU_N], 0, INITIAL_POS_VAR, INITIAL_VEL_VAR, qaccelXY);
    kalmanInit(&kfUp, estimate.position.v[ENU_U], 0, INITIAL_POS_VAR, INITIAL_VEL_VAR, Q_ACCEL_Z);
    vector3Zero(&estimate.velocity);
    stateReset();
}

void positionEstimatorResetZ(void)
{
    zResetTimeUs = estimatorTimeUs();
    ++zGeneration;
    kalmanInit(&kfUp, 0, 0, INITIAL_POS_VAR, INITIAL_VEL_VAR, Q_ACCEL_Z);
    estimate.position.v[ENU_U] = 0;
    estimate.velocity.v[ENU_U] = 0;
    estimate.isValidZ = zObservationSeen = anchorSeen = false;
#ifdef USE_GPS
    gpsAltOffsetSet = false;
#endif
#ifdef USE_BARO
    baroOffsetSet = false;
#endif
#ifdef USE_RANGEFINDER
    rangefinderOffsetSet = false;
#endif
    stateReset();
}

static void resetXY(uint64_t timeUs, float accelNoise)
{
    xyResetTimeUs = timeUs;
    kalmanInit(&kfEast, 0, 0, INITIAL_POS_VAR, INITIAL_VEL_VAR, accelNoise);
    kalmanInit(&kfNorth, 0, 0, INITIAL_POS_VAR, INITIAL_VEL_VAR, accelNoise);
    estimate.position.v[ENU_E] = estimate.position.v[ENU_N] = 0;
    estimate.velocity.v[ENU_E] = estimate.velocity.v[ENU_N] = 0;
    estimate.isValidXY = xyObservationSeen = false;
#ifdef USE_GPS
    gpsArmLocationSet = sensors(SENSOR_GPS) && STATE(GPS_FIX);
    if (gpsArmLocationSet) {
        armLocationGps = gpsSol.llh;
        longitudeScale = getGpsCosLat();
    }
#endif
    stateReset();
}

void positionEstimatorResetXY(void)
{
    ++xyGeneration;
    resetXY(estimatorTimeUs(), Q_ACCEL_XY);
}

static void enableXY(bool enable, uint64_t timeUs)
{
    if (enable && !xyEnabled) {
        resetXY(timeUs, qaccelXY);
    } else if (!enable) {
        estimate.isValidXY = false;
        snapshot.xyValid = false;
    }
    xyEnabled = enable;
}

void positionEstimatorEnableXY(bool enable)
{
    if (enable != xyEnabled) {
        ++xyGeneration;
    }
    enableXY(enable, estimatorTimeUs());
}

void positionEstimatorInit(void)
{
#ifdef USE_POSITION_HOLD
    qaccelXY = Q_ACCEL_XY * (autopilotConfig()->positionA > 1 ? 30.0f / autopilotConfig()->positionA : 15.0f);
#endif
    memset(&timing, 0, sizeof(timing));
    memset(&estimate, 0, sizeof(estimate));
    xyEnabled = false;
    accelSeen = false;
#ifdef USE_GPS
    gpsArmLocationSet = gpsAltOffsetSet = false;
    memset(&gpsPositionFused, 0, sizeof(gpsPositionFused));
    memset(&gpsVelocityFused, 0, sizeof(gpsVelocityFused));
    timing.gpsPosition.receiverTowMs = timing.gpsVelocity.receiverTowMs = POSITION_GPS_TOW_UNKNOWN;
#endif
#ifdef USE_BARO
    baroOffsetSet = false;
#endif
#ifdef USE_RANGEFINDER
    rangefinderOffsetSet = false;
#endif
    readTimingConfig();
    resetTimeline();
    estimatorInitialized = true;
}

static void refreshTimingConfig(void)
{
    const positionConfig_t *config = positionConfig();
    if (delayMs != config->estimator_delay_max_ms || gpsPositionDelayMs != config->gps_pos_delay_ms ||
        gpsVelocityDelayMs != config->gps_vel_delay_ms || configuredGpsProvider != gpsProvider()) {
        resetTimeline();
        readTimingConfig();
#ifdef USE_GPS
        timing.gpsPosition.receiverTowMs = timing.gpsVelocity.receiverTowMs = POSITION_GPS_TOW_UNKNOWN;
#endif
    }

    if (configuredAltitudeSource != config->altitude_source) {
        configuredAltitudeSource = config->altitude_source;
        positionEstimatorResetZ();
    }
    if (configuredPositionSource != positionSource()) {
        configuredPositionSource = positionSource();
        positionEstimatorResetXY();
    }
}

static positionObservation_t *observationAt(unsigned index)
{
    return &observations[(observationHead + index) % OBSERVATION_QUEUE_SIZE];
}

#if defined(USE_GPS) || defined(USE_BARO) || defined(USE_RANGEFINDER)
static void queueObservation(const positionObservation_t *observation)
{
    if (!estimatorInitialized) {
        return;
    }
    refreshTimingConfig();
    if (!timing.delayConfigValid) {
        return;
    }
    if (timelineStarted && observation->sampleTimeUs < timing.fusionTimeUs) {
        ++timing.lateObservations;
        return;
    }
    if (timing.observationCount == OBSERVATION_QUEUE_SIZE) {
        ++timing.observationOverflows;
        return;
    }

    // Bounded stable insertion. Position and velocity can arrive out of
    // measurement order, including within the same GPS frame.
    unsigned index = timing.observationCount;
    while (index > 0 && observationAt(index - 1)->sampleTimeUs > observation->sampleTimeUs) {
        *observationAt(index) = *observationAt(index - 1);
        --index;
    }
    positionObservation_t *entry = observationAt(index);
    *entry = *observation;
    entry->xyGeneration = xyGeneration;
    entry->zGeneration = zGeneration;
    ++timing.observationCount;
}
#endif

bool positionEstimatorHasPendingImu(void)
{
    return positionImuPending;
}

void positionEstimatorCaptureImu(void)
{
#if defined(USE_ACC) || defined(UNIT_TEST)
    if (!estimatorInitialized || !acc.isAccelUpdatedAtLeastOnce ||
        (accelSeen && acc.sampleTimeUs == lastAccelTimeUs)) {
        return;
    }

    refreshTimingConfig();
    if (!timing.delayConfigValid) {
        return;
    }
    lastAccelTimeUs = acc.sampleTimeUs;
    accelSeen = true;
    const timeUs_t now = micros();
    if (cmpTimeUs(now, lastAccelTimeUs) > IMU_MAX_GAP_US) {
        return;
    }

    positionImuSample_t sample = {0};
    sample.timeUs = mavlinkTimeUs((uint32_t)now);
    if (imuHistory.count) {
        const uint64_t previous = positionImuHistoryNewest(&imuHistory)->timeUs;
        if (sample.timeUs <= previous) {
            ++timing.imuTimingErrors;
            return;
        }
        if (sample.timeUs - previous > IMU_MAX_GAP_US) {
            ++timing.imuTimingErrors;
            resetTimeline();
        } else if (imuHistory.count == POSITION_IMU_HISTORY_SIZE &&
                   (!timelineStarted || positionImuHistoryAt(&imuHistory, 0)->timeUs > timing.fusionTimeUs)) {
            // Losing a required interval invalidates the timeline.
            ++timing.imuHistoryOverflows;
            resetTimeline();
        } else {
            sample.dtUs = sample.timeUs - previous;
        }
    }

    sample.accelBody = accelBodyG();
    sample.accelENU = linearAccelENU(&sample.accelBody);
    sample.armed = ARMING_FLAG(ARMED);
    sample.headingValid = imuIsHeadingValid();
    sample.magHeadingFresh = imuIsMagHeadingValid();
    getQuaternion(&sample.attitude);
    for (unsigned i = 0; i < XYZ_AXIS_COUNT; ++i) {
        sample.gyroBody.v[i] = gyro.gyroADCf[i];
        if (!float32IsFinite(sample.accelENU.v[i]) || !float32IsFinite(sample.gyroBody.v[i])) {
            ++timing.imuTimingErrors;
            return;
        }
    }
    for (unsigned i = 0; i < ARRAYLEN(sample.attitude.v); ++i) {
        if (!float32IsFinite(sample.attitude.v[i])) {
            ++timing.imuTimingErrors;
            return;
        }
    }
    positionImuHistoryPush(&imuHistory, &sample);
    positionImuPending = true;
    timing.imuCount = imuHistory.count;
#endif
}

#ifdef USE_GPS
// Scale an independent, measured horizontal acceleration into a reason to
// distrust the gravity direction. No GNSS vector enters the attitude estimate.
static void fitHorizontalAcceleration(void)
{
    const horizontalVelocitySample_t *samples = attitudeMotion.samples;
    const unsigned count = attitudeMotion.count;
    attitudeMotion.northAccel = attitudeMotion.eastAccel = 0;
    attitudeMotion.fitQuality = attitudeMotion.suppression = 0;
    if (count < 3 || samples[count - 1].timeUs - samples[0].timeUs < ACC_WEIGHT_MIN_SPAN_US) {
        return;
    }
    float t[ACC_WEIGHT_WINDOW_SIZE], meanT = 0, meanN = 0, meanE = 0, quality = 1;
    for (unsigned i = 0; i < count; ++i) {
        t[i] = (samples[i].timeUs - samples[0].timeUs) * 1e-6f;
        meanT += t[i];
        meanN += samples[i].north;
        meanE += samples[i].east;
        quality = MIN(quality, samples[i].quality);
    }
    const float invCount = 1.0f / count;
    meanT *= invCount;
    meanN *= invCount;
    meanE *= invCount;
    float varianceT = 0, slopeN = 0, slopeE = 0;
    for (unsigned i = 0; i < count; ++i) {
        const float dt = t[i] - meanT;
        varianceT += sq(dt);
        slopeN += dt * (samples[i].north - meanN);
        slopeE += dt * (samples[i].east - meanE);
    }
    slopeN /= varianceT;
    slopeE /= varianceT;
    float maxResidualSq = 0;
    for (unsigned i = 0; i < count; ++i) {
        const float dt = t[i] - meanT;
        const float residualSq = sq(samples[i].north - meanN - slopeN * dt) +
                                 sq(samples[i].east - meanE - slopeE * dt);
        maxResidualSq = MAX(maxResidualSq, residualSq);
    }
    const float acceleration = sqrtf(sq(slopeN) + sq(slopeE));
    // A velocity step or isolated bad fix cannot instantaneously remove tilt
    // correction. Inconsistent velocity samples reduce confidence in the fit.
    const float consistency = constrainf((30.0f - sqrtf(maxResidualSq)) / 20.0f, 0, 1);
    attitudeMotion.northAccel = slopeN;
    attitudeMotion.eastAccel = slopeE;
    attitudeMotion.fitQuality = acceleration > 2.0f * GRAVITY_CMSS ? 0 : quality * consistency;
    // Full gravity correction below 0.05 g; fully suppress by 0.20 g with a reliable fit.
    attitudeMotion.suppression = attitudeMotion.fitQuality *
        constrainf((acceleration / GRAVITY_CMSS - 0.05f) / 0.15f, 0, 1);
}

static void captureAttitudeVelocity(const gpsSolutionData_t *solution, uint32_t receivedUs, uint32_t towMs)
{
    if (!imuConfig()->acc_gnss_weight || !ARMING_FLAG(ARMED)) {
        attitudeMotion.count = 0;
        attitudeMotion.weight = 1.0f;
        return;
    }
    const uint16_t dop = gpsDopOrFallback(solution->dop.hdop, solution->dop.pdop);
    const uint32_t sAcc = solution->acc.sAcc; // mm/s; zero means unavailable
    float quality = sAcc ? constrainf((1000.0f - sAcc) / 500.0f, 0, 1) : 0.75f;
    if (dop) {
        quality *= constrainf((400.0f - dop) / 200.0f, 0, 1);
    }
    if (!STATE(GPS_FIX) || solution->numSat < 6 || (!dop && !sAcc) || quality <= 0) {
        attitudeMotion.count = 0;
        return;
    }

    uint32_t nextTimeUs = 0;
    if (attitudeMotion.count) {
        const uint32_t arrivalStep = receivedUs - attitudeMotion.receivedUs;
        const bool hasTow = towMs < GPS_WEEK_MS;
        uint32_t step = arrivalStep;
        const bool clockChanged = hasTow != (attitudeMotion.towMs < GPS_WEEK_MS);
        if (hasTow && !clockChanged) {
            const uint32_t elapsedMs = (towMs + GPS_WEEK_MS - attitudeMotion.towMs) % GPS_WEEK_MS;
            step = MIN(elapsedMs, ACC_WEIGHT_MAX_STEP_US / 1000 + 1U) * 1000U;
        }
        if (clockChanged || arrivalStep > ACC_WEIGHT_MAX_STEP_US || step > ACC_WEIGHT_MAX_STEP_US) {
            attitudeMotion.count = 0;
        } else if (step < ACC_WEIGHT_MIN_STEP_US) {
            return;
        } else {
            nextTimeUs = attitudeMotion.samples[attitudeMotion.count - 1].timeUs + step;
        }
    }
    unsigned skip = 0;
    while (skip < attitudeMotion.count &&
        (attitudeMotion.count - skip == ACC_WEIGHT_WINDOW_SIZE ||
         nextTimeUs - attitudeMotion.samples[skip].timeUs > ACC_WEIGHT_MAX_SPAN_US)) {
        ++skip;
    }
    if (skip) {
        attitudeMotion.count -= skip;
        memmove(attitudeMotion.samples, attitudeMotion.samples + skip, attitudeMotion.count * sizeof(attitudeMotion.samples[0]));
    }
    attitudeMotion.samples[attitudeMotion.count++] = (horizontalVelocitySample_t) {
        .timeUs = nextTimeUs, .north = solution->velned.velN, .east = solution->velned.velE, .quality = quality,
    };
    attitudeMotion.receivedUs = receivedUs;
    attitudeMotion.towMs = towMs;
    fitHorizontalAcceleration();
}

static bool queueGpsObservation(positionObservation_t *observation, uint16_t delay,
                                positionEstimatorGpsTiming_t *last)
{
    const uint64_t received = observation->receivedTimeUs;
    const uint32_t tow = observation->receiverTowMs;
    if (tow < GPS_WEEK_MS && last->receiverTowMs < GPS_WEEK_MS &&
        received - last->receivedTimeUs < MEASUREMENT_TIMEOUT_US) {
        const uint32_t elapsed = (tow + GPS_WEEK_MS - last->receiverTowMs) % GPS_WEEK_MS;
        if (!elapsed || elapsed > GPS_WEEK_MS / 2) {
            ++timing.lateObservations;
            return false;
        }
    }

    const uint32_t delayUs = delay * 1000U;
    // Startup saturation is explicit; an observation before the first IMU
    // cannot initialize a delayed KF and will be counted as late.
    observation->sampleTimeUs = received >= delayUs ? received - delayUs : 0;
    *last = (positionEstimatorGpsTiming_t) {
        .sampleTimeUs = observation->sampleTimeUs,
        .receivedTimeUs = received,
        .receiverTowMs = tow,
    };
    queueObservation(observation);
    return true;
}
#endif

float positionEstimatorGetAttitudeAccWeight(timeUs_t currentTimeUs)
{
#ifdef USE_GPS
    const uint32_t now = (uint32_t)currentTimeUs;
    const uint32_t age = now - attitudeMotion.receivedUs + (uint32_t)gpsVelocityDelayMs * 1000U;
    if (!STATE(GPS_FIX) || !sensors(SENSOR_GPS) || age > 500000U) {
        attitudeMotion.count = 0;
    }
    // Fade confidence between 0.25 and 0.50 s of sample age. A slew limit
    // also makes a fix loss or sudden change in fit quality a smooth transition.
    const float freshness = constrainf((500000.0f - age) / 250000.0f, 0, 1);
    const float target = attitudeMotion.count ? 1.0f - freshness * attitudeMotion.suppression : 1.0f;
    const float dt = MIN(now - attitudeMotion.lastReadUs, 1000000U) * 1e-6f;
    attitudeMotion.weight += constrainf(target - attitudeMotion.weight, -5.0f * dt, 2.0f * dt);
    attitudeMotion.lastReadUs = now;
    if (debugMode == DEBUG_ATTITUDE_ACC_WEIGHT) {
        debug[3] = attitudeMotion.count ? lrintf(constrainf(attitudeMotion.northAccel, INT16_MIN, INT16_MAX)) : 0;
        debug[4] = attitudeMotion.count ? lrintf(constrainf(attitudeMotion.eastAccel, INT16_MIN, INT16_MAX)) : 0;
        debug[5] = attitudeMotion.count ? (int16_t)MIN(age / 1000, (uint32_t)INT16_MAX) : -1;
        debug[6] = attitudeMotion.count ? lrintf(1000.0f * attitudeMotion.fitQuality) : 0;
        debug[7] = attitudeMotion.count;
    }
    return attitudeMotion.weight;
#else
    UNUSED(currentTimeUs);
    return 1.0f;
#endif
}

void positionEstimatorCaptureGps(const gpsSolutionData_t *solution, bool position, bool horizontalVelocity,
                                 bool verticalVelocity, uint32_t receiverTowMs)
{
#ifdef USE_GPS
    if (!estimatorInitialized) {
        return;
    }
    refreshTimingConfig();
    if (!timing.delayConfigValid) {
        return;
    }
    positionObservation_t observation = {
        .receivedTimeUs = estimatorTimeUs(),
        .receiverTowMs = receiverTowMs,
    };
    const uint16_t xyDop = gpsDopOrFallback(solution->dop.hdop, solution->dop.pdop);
    const uint16_t zDop = gpsDopOrFallback(solution->dop.vdop, solution->dop.pdop);
    if (position) {
        observation.kind = OBS_GPS_POSITION;
        observation.llh = solution->llh;
        observation.varianceXY = gpsR(R_GPS_POS_BASE, xyDop);
        const float baroPreference = positionConfig()->altitude_prefer_baro * 0.01f;
        observation.varianceZ = gpsR(R_GPS_ALT_BASE, zDop) * (1.0f + baroPreference * 2.0f);
        queueGpsObservation(&observation, gpsPositionDelayMs, &timing.gpsPosition);
    }
    if (horizontalVelocity || verticalVelocity) {
        observation.kind = OBS_GPS_VELOCITY;
        observation.value = (vector3_t){{solution->velned.velE, solution->velned.velN, -(float)solution->velned.velD}};
        observation.varianceXY = horizontalVelocity ? gpsR(R_GPS_VEL_BASE, xyDop) : 0;
        observation.varianceZ = verticalVelocity ? gpsR(R_GPS_VEL_BASE, zDop) : 0;
        if (queueGpsObservation(&observation, gpsVelocityDelayMs, &timing.gpsVelocity) && horizontalVelocity) {
            // The AHRS runs on the scheduler clock. In SITL, the navigation
            // observation's MAVLink boot clock runs separately on host time.
            captureAttitudeVelocity(solution, (uint32_t)micros(), receiverTowMs);
        }
    }
#else
    UNUSED(solution);
    UNUSED(position);
    UNUSED(horizontalVelocity);
    UNUSED(verticalVelocity);
    UNUSED(receiverTowMs);
#endif
}

#if defined(USE_BARO) || defined(USE_RANGEFINDER)
static void captureAltitude(observationKind_e kind, float altitude, float variance)
{
    const uint64_t now = estimatorTimeUs();
    const positionObservation_t observation = {
        .sampleTimeUs = now,
        .receivedTimeUs = now,
        .kind = kind,
        .value.v = {0, 0, altitude},
        .varianceZ = variance,
    };
    queueObservation(&observation);
}
#endif

#ifdef USE_BARO
void positionEstimatorCaptureBaro(float altitudeCm)
{
    const uint8_t source = positionConfig()->altitude_source;
    if (source == ALTITUDE_SOURCE_GPS_ONLY || source == ALTITUDE_SOURCE_RANGEFINDER_ONLY) {
        return;
    }
    const float preference = constrainf(positionConfig()->altitude_prefer_baro * 0.01f, 0.01f, 1.0f);
    captureAltitude(OBS_BARO, altitudeCm, R_BARO_ALT / preference);
}
#endif

#ifdef USE_RANGEFINDER
void positionEstimatorCaptureRangefinder(void)
{
    const uint8_t source = positionConfig()->altitude_source;
    if (source == ALTITUDE_SOURCE_GPS_ONLY || source == ALTITUDE_SOURCE_BARO_ONLY) {
        return;
    }
    float altitudeCm;
    if (rangefinderSampleAltitudeCm(&altitudeCm, positionConfig()->rangefinder_max_range_cm)) {
        const float variance = source == ALTITUDE_SOURCE_RANGEFINDER_PREFER ||
                               source == ALTITUDE_SOURCE_RANGEFINDER_ONLY ? R_RANGEFINDER_ALT * 0.25f : R_RANGEFINDER_ALT;
        captureAltitude(OBS_RANGEFINDER, altitudeCm, variance);
    }
}
#endif

#ifdef USE_OPTICALFLOW
void positionEstimatorCaptureOpticalFlow(void)
{
#ifdef USE_RANGEFINDER
    if (!sensors(SENSOR_OPTICALFLOW) || !isOpticalflowHealthy()) {
        return;
    }
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    if (positionSource() == POSHOLD_SOURCE_GPS_ONLY) {
        return;
    }
#endif
    const uint8_t source = positionConfig()->altitude_source;
    if (source == ALTITUDE_SOURCE_BARO_ONLY || source == ALTITUDE_SOURCE_GPS_ONLY) {
        return;
    }
    float maxRange = positionConfig()->rangefinder_max_range_cm;
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    maxRange = fminf(maxRange, posHoldConfig()->opticalflowMaxRange);
#endif
    float altitudeCm;
    if (!rangefinderSampleAltitudeCm(&altitudeCm, maxRange)) {
        return;
    }
    const opticalflow_t *flow = getOpticalFlowData();
    const float variance = opticalFlowR(flow->quality);
    if (variance < 0) {
        return;
    }

    // The driver has already compensated gyro rotation. Use the AHRS and
    // healthy, held rangefinder height available at this observation epoch.
    const float right = flow->processedFlowRates.x * altitudeCm * cos_approx(DECIDEGREES_TO_RADIANS(attitude.values.roll));
    const float forward = flow->processedFlowRates.y * altitudeCm * cos_approx(DECIDEGREES_TO_RADIANS(attitude.values.pitch));
    const float yaw = DECIDEGREES_TO_RADIANS(attitude.values.yaw);
    const float cosYaw = cos_approx(yaw);
    const float sinYaw = sin_approx(yaw);
    const uint64_t now = estimatorTimeUs();
    const positionObservation_t observation = {
        .sampleTimeUs = now,
        .receivedTimeUs = now,
        .kind = OBS_FLOW,
        .value.v = {forward * sinYaw - right * cosYaw, forward * cosYaw + right * sinYaw, 0},
        .varianceXY = variance,
    };
    queueObservation(&observation);
#endif
}
#endif

// Both fusion and output replay use the same interval traversal. An IMU
// sample supplies constant acceleration over its measured integration interval.
static void predictTo(positionKalman_t *east, positionKalman_t *north, positionKalman_t *up,
                      uint64_t *from, uint64_t to, unsigned *imuIndex)
{
    while (*from < to) {
        const positionImuSample_t *imu = positionImuHistoryAt(&imuHistory, *imuIndex);
        if (imu->timeUs <= *from) {
            ++*imuIndex;
            continue;
        }
        const uint64_t end = MIN(to, imu->timeUs);
        const uint64_t xyStart = MAX(*from, xyResetTimeUs);
        const uint64_t zStart = MAX(*from, zResetTimeUs);
        // The timestamp difference fits in 32 bits because capture bounds
        // each interval before inserting it in the contiguous history.
        if (xyEnabled && imu->armed && end > xyStart) {
            const float dt = (uint32_t)(end - xyStart) * 1e-6f;
            kalmanPredict(east, dt, imu->accelENU.v[ENU_E]);
            kalmanPredict(north, dt, imu->accelENU.v[ENU_N]);
        }
        if (end > zStart) {
            const float dt = (uint32_t)(end - zStart) * 1e-6f;
            kalmanPredict(up, dt, imu->armed ? imu->accelENU.v[ENU_U] : 0);
        }
        *from = end;
    }
}

#if defined(USE_GPS) || defined(USE_OPTICALFLOW)
static void markXYObservation(uint64_t time, unsigned flags)
{
    xyObservationSeen = true;
    xyObservationTimeUs = time;
    sourceFlags |= flags;
}

#endif

#if defined(USE_BARO) || defined(USE_GPS) || defined(USE_RANGEFINDER)
static void markZObservation(uint64_t time, unsigned flags)
{
    zObservationSeen = true;
    zObservationTimeUs = time;
    sourceFlags |= flags;
}
#endif

#ifdef USE_GPS
static void markGpsFusion(const positionObservation_t *observation, float innovation)
{
    positionEstimatorGpsTiming_t *fused = observation->kind == OBS_GPS_POSITION ? &gpsPositionFused : &gpsVelocityFused;
    *fused = (positionEstimatorGpsTiming_t) {
        .sampleTimeUs = observation->sampleTimeUs,
        .receivedTimeUs = observation->receivedTimeUs,
        .fusedTimeUs = timing.fusionTimeUs,
        .fusionExecutionUs = estimatorTimeUs(),
        .receiverTowMs = observation->receiverTowMs,
        .eastInnovation = innovation,
    };
    positionEstimatorGpsTiming_t *latest = observation->kind == OBS_GPS_POSITION ? &timing.gpsPosition : &timing.gpsVelocity;
    if (latest->receivedTimeUs == observation->receivedTimeUs) {
        *latest = *fused;
    }
}

static void fuseGps(const positionObservation_t *obs, bool allowXY, bool allowZ)
{
    if (!sensors(SENSOR_GPS)) {
        return;
    }
#if defined(USE_POSITION_HOLD) && !defined(USE_WING)
    allowXY = allowXY && configuredPositionSource != POSHOLD_SOURCE_OPTICALFLOW_ONLY;
#endif
    allowZ = allowZ && configuredAltitudeSource != ALTITUDE_SOURCE_BARO_ONLY &&
                       configuredAltitudeSource != ALTITUDE_SOURCE_RANGEFINDER_ONLY;
    float innovation = 0;
    bool fused = false;
    if (obs->kind == OBS_GPS_POSITION) {
        if (allowXY) {
            if (!gpsArmLocationSet) {
                // Establish the horizontal origin at this historical fix.
                // Flow may have initialized velocity in the same ENU axes.
                armLocationGps = obs->llh;
                gpsArmLocationSet = true;
                longitudeScale = getGpsCosLat();
                kalmanInit(&kfEast, 0, kalmanGetVelocity(&kfEast), INITIAL_POS_VAR,
                           kalmanGetVelocityVariance(&kfEast), kfEast.Q_accel);
                kalmanInit(&kfNorth, 0, kalmanGetVelocity(&kfNorth), INITIAL_POS_VAR,
                           kalmanGetVelocityVariance(&kfNorth), kfNorth.Q_accel);
                stateReset();
            }
            vector2_t distance;
            GPS_distance2d(&armLocationGps, &obs->llh, &distance);
            innovation = distance.v[EF_EAST] - kalmanGetPosition(&kfEast);
            kalmanUpdatePosition(&kfEast, distance.v[EF_EAST], obs->varianceXY);
            kalmanUpdatePosition(&kfNorth, distance.v[EF_NORTH], obs->varianceXY);
            markXYObservation(obs->sampleTimeUs, 1u << 0);
            fused = true;
        }
        if (allowZ) {
            if (!gpsAltOffsetSet) {
                gpsAltOffsetCm = obs->llh.altCm;
                gpsAltOffsetSet = true;
            }
            kalmanUpdatePosition(&kfUp, obs->llh.altCm - gpsAltOffsetCm, obs->varianceZ);
            markZObservation(obs->sampleTimeUs, 1u << 1);
            anchorSeen = true;
            anchorTimeUs = obs->sampleTimeUs;
            fused = true;
        }
    } else {
        if (allowXY && gpsArmLocationSet && obs->varianceXY > 0) {
            innovation = obs->value.v[ENU_E] - kalmanGetVelocity(&kfEast);
            kalmanUpdateVelocity(&kfEast, obs->value.v[ENU_E], obs->varianceXY);
            kalmanUpdateVelocity(&kfNorth, obs->value.v[ENU_N], obs->varianceXY);
            markXYObservation(obs->sampleTimeUs, 1u << 0);
            fused = true;
        }
        if (allowZ && obs->varianceZ > 0) {
            kalmanUpdateVelocity(&kfUp, obs->value.v[ENU_U], obs->varianceZ);
            markZObservation(obs->sampleTimeUs, 1u << 1);
            fused = true;
        }
    }
    if (fused) {
        markGpsFusion(obs, innovation);
    }
}
#endif

static void fuseObservation(const positionObservation_t *obs)
{
    const uint64_t epoch = obs->sampleTimeUs;
    const bool allowXY = xyEnabled && obs->xyGeneration == xyGeneration && epoch >= xyResetTimeUs;
    const bool allowZ = obs->zGeneration == zGeneration && epoch >= zResetTimeUs;
    switch (obs->kind) {
#ifdef USE_GPS
    case OBS_GPS_POSITION:
    case OBS_GPS_VELOCITY:
        fuseGps(obs, allowXY, allowZ);
        break;
#endif
#ifdef USE_BARO
    case OBS_BARO:
        if (allowZ) {
            const float raw = obs->value.v[ENU_U];
            if (!baroOffsetSet) {
                baroAltOffsetCm = raw;
                baroOffsetSet = true;
            }
            kalmanUpdatePosition(&kfUp, raw - baroAltOffsetCm, obs->varianceZ);
            markZObservation(epoch, 1u << 2);
            if (ARMING_FLAG(ARMED) && anchorSeen && epoch - anchorTimeUs <= ANCHOR_MAX_AGE_US) {
                const float ideal = raw - kalmanGetPosition(&kfUp);
                baroAltOffsetCm += CROSS_CAL_ALPHA * (ideal - baroAltOffsetCm);
            }
        }
        break;
#endif
#ifdef USE_RANGEFINDER
    case OBS_RANGEFINDER:
        if (allowZ) {
            const float altitude = obs->value.v[ENU_U];
            if (!rangefinderOffsetSet) {
                rangefinderAltOffsetCm = altitude;
                rangefinderOffsetSet = true;
            }
            kalmanUpdatePosition(&kfUp, altitude - rangefinderAltOffsetCm, obs->varianceZ);
            markZObservation(epoch, 1u << 3);
            anchorSeen = true;
            anchorTimeUs = epoch;
        }
        break;
#endif
#ifdef USE_OPTICALFLOW
    case OBS_FLOW:
        if (allowXY) {
            kalmanUpdateVelocity(&kfEast, obs->value.v[ENU_E], obs->varianceXY);
            kalmanUpdateVelocity(&kfNorth, obs->value.v[ENU_N], obs->varianceXY);
            markXYObservation(epoch, 1u << 4);
        }
        break;
#endif
    default:
        break;
    }
    UNUSED(allowXY);
    UNUSED(allowZ);
}

static bool isPositionDebug(void)
{
    return debugMode == DEBUG_POSITION_TIMING || debugMode == DEBUG_POSITION_GPS_TIMING ||
           debugMode == DEBUG_POSITION_PREDICTION;
}

#ifdef USE_GPS
static uint16_t debugTimestampMs(uint64_t timeUs)
{
    return (uint16_t)(timeUs / 1000);
}
#endif

static void debugTiming(timeUs_t start, timeUs_t predictionDuration)
{
    if (debugMode == DEBUG_POSITION_TIMING) {
        debug[0] = (timing.outputTimeUs >= timing.fusionTimeUs && timelineStarted) ?
            (int16_t)((timing.outputTimeUs - timing.fusionTimeUs) / 1000) : -1;
        debug[1] = timing.imuCount;
        debug[2] = timing.observationCount;
        debug[3] = (uint16_t)timing.lateObservations;
        debug[4] = (uint16_t)timing.observationOverflows;
        debug[5] = (uint16_t)timing.imuTimingErrors;
        debug[6] = (uint16_t)timing.imuHistoryOverflows;
        debug[7] = timing.delayConfigValid;
#ifdef USE_GPS
    } else if (debugMode == DEBUG_POSITION_GPS_TIMING) {
        debug[0] = debugTimestampMs(gpsPositionFused.sampleTimeUs);
        debug[1] = debugTimestampMs(gpsPositionFused.receivedTimeUs);
        debug[2] = debugTimestampMs(gpsPositionFused.fusedTimeUs);
        debug[3] = debugTimestampMs(gpsVelocityFused.sampleTimeUs);
        debug[4] = debugTimestampMs(gpsVelocityFused.receivedTimeUs);
        debug[5] = debugTimestampMs(gpsVelocityFused.fusedTimeUs);
        debug[6] = debugTimestampMs(gpsPositionFused.fusionExecutionUs);
        debug[7] = debugTimestampMs(gpsVelocityFused.fusionExecutionUs);
#endif
    } else if (debugMode == DEBUG_POSITION_PREDICTION) {
        debug[0] = lrintf(constrainf(kalmanGetPosition(&kfEast) * 0.1f, INT16_MIN, INT16_MAX));
        debug[1] = lrintf(constrainf(kalmanGetVelocity(&kfEast) * 0.1f, INT16_MIN, INT16_MAX));
        debug[2] = lrintf(constrainf(estimate.position.v[ENU_E] * 0.1f, INT16_MIN, INT16_MAX));
        debug[3] = lrintf(constrainf(estimate.velocity.v[ENU_E] * 0.1f, INT16_MIN, INT16_MAX));
#ifdef USE_GPS
        debug[4] = lrintf(constrainf(gpsPositionFused.eastInnovation * 0.1f, INT16_MIN, INT16_MAX));
        debug[5] = lrintf(constrainf(gpsVelocityFused.eastInnovation * 0.1f, INT16_MIN, INT16_MAX));
#endif
        debug[6] = MIN(predictionDuration, (timeUs_t)INT16_MAX);
        debug[7] = MIN(micros() - start, (timeUs_t)INT16_MAX);
    }
}

void positionEstimatorUpdate(void)
{
    positionImuPending = false;
    const timeUs_t start = micros();
    const uint64_t now = mavlinkTimeUs((uint32_t)start);
    refreshTimingConfig();

    if (!estimatorInitialized || !timing.delayConfigValid || !imuHistory.count) {
        debugTiming(start, 0);
        return;
    }
    const positionImuSample_t *newest = positionImuHistoryNewest(&imuHistory);
    if (now - newest->timeUs > IMU_MAX_GAP_US) {
        ++timing.imuTimingErrors;
        resetTimeline();
        debugTiming(start, 0);
        return;
    }

    const bool wantXY = positionEstimatorWantXYFusion();
    if (wantXY != xyEnabled) {
        enableXY(wantXY, newest->timeUs);
    }
#ifdef USE_GPS
    if (gpsArmLocationSet && longitudeScale != getGpsCosLat()) {
        // Keep the continuous state and invalidate queued XY observations from
        // the old projection. Z can still use their independent altitude.
        longitudeScale = getGpsCosLat();
        xyResetTimeUs = timing.outputTimeUs;
        ++xyGeneration;
        xyObservationSeen = estimate.isValidXY = false;
        kalmanInit(&kfEast, estimate.position.v[ENU_E], estimate.velocity.v[ENU_E],
                   INITIAL_POS_VAR, INITIAL_VEL_VAR, kfEast.Q_accel);
        kalmanInit(&kfNorth, estimate.position.v[ENU_N], estimate.velocity.v[ENU_N],
                   INITIAL_POS_VAR, INITIAL_VEL_VAR, kfNorth.Q_accel);
        stateReset();
    }
#endif
    if (timelineStarted && newest->timeUs == timing.outputTimeUs) {
        return;
    }
    if (!timelineStarted) {
        timing.fusionTimeUs = positionImuHistoryAt(&imuHistory, 0)->timeUs;
        timelineStarted = true;
    }

    const uint64_t horizonUs = delayMs * 1000U;
    const uint64_t target = newest->timeUs > horizonUs ? newest->timeUs - horizonUs : 0;
    const uint64_t fusionTarget = MAX(timing.fusionTimeUs, target);
    unsigned imuIndex = 0;
    sourceFlags = 0;
    while (timing.observationCount && observationAt(0)->sampleTimeUs <= fusionTarget) {
        const positionObservation_t *obs = observationAt(0);
        if (delayMs && obs->sampleTimeUs < timing.fusionTimeUs) {
            ++timing.lateObservations;
        } else {
            uint64_t epoch = obs->sampleTimeUs;
            if (!delayMs && epoch > timing.fusionTimeUs) {
                // Legacy mode applies observations on the next navigation tick,
                // preserving its full-step process noise and predict/update order.
                unsigned endpoint = imuIndex;
                while (positionImuHistoryAt(&imuHistory, endpoint)->timeUs < epoch) {
                    ++endpoint;
                }
                epoch = positionImuHistoryAt(&imuHistory, endpoint)->timeUs;
            }
            predictTo(&kfEast, &kfNorth, &kfUp, &timing.fusionTimeUs, epoch, &imuIndex);
            fuseObservation(obs);
        }
        observationHead = (observationHead + 1) % OBSERVATION_QUEUE_SIZE;
        --timing.observationCount;
    }
    predictTo(&kfEast, &kfNorth, &kfUp, &timing.fusionTimeUs, fusionTarget, &imuIndex);

    const bool measurePrediction = isPositionDebug();
    const timeUs_t predictionStart = measurePrediction ? micros() : 0;
    positionKalman_t east = kfEast, north = kfNorth, up = kfUp;
    timing.outputTimeUs = timing.fusionTimeUs;
    predictTo(&east, &north, &up, &timing.outputTimeUs, newest->timeUs, &imuIndex);
    const timeUs_t predictionDuration = measurePrediction ? micros() - predictionStart : 0;

    estimate.position = (vector3_t){{kalmanGetPosition(&east), kalmanGetPosition(&north), kalmanGetPosition(&up)}};
    estimate.velocity = (vector3_t){{kalmanGetVelocity(&east), kalmanGetVelocity(&north), kalmanGetVelocity(&up)}};
    estimate.isValidXY = xyEnabled && observationAge(xyObservationSeen, xyObservationTimeUs) < MEASUREMENT_TIMEOUT_US;
    estimate.isValidZ = observationAge(zObservationSeen, zObservationTimeUs) < MEASUREMENT_TIMEOUT_US;
    const float xyVariance = (kalmanGetPositionVariance(&east) + kalmanGetPositionVariance(&north)) * 0.5f;
    estimate.trustXY = 1.0f / (1.0f + xyVariance / 10000.0f);
    estimate.trustZ = 1.0f / (1.0f + kalmanGetPositionVariance(&up) / 10000.0f);
    captureState(newest, &east, &north, &up);
    debugTiming(start, predictionDuration);
}

const positionEstimate3d_t *positionEstimatorGetEstimate(void)
{
    return &estimate;
}

float positionEstimatorGetAltitudeCm(void)
{
    return estimate.position.v[ENU_U];
}

float positionEstimatorGetAltitudeDerivative(void)
{
    return estimate.velocity.v[ENU_U];
}

bool positionEstimatorIsValidXY(void)
{
    return estimate.isValidXY;
}

bool positionEstimatorIsValidZ(void)
{
    return estimate.isValidZ;
}

float positionEstimatorGetTrustXY(void)
{
    return estimate.trustXY;
}

bool positionEstimatorIsHeadingRequired(void)
{
    // If configured for optical flow only, heading is not required
#if defined(USE_GPS) && defined(USE_POSITION_HOLD) && !defined(USE_WING)
    if (posHoldConfig()->positionSource == POSHOLD_SOURCE_OPTICALFLOW_ONLY) {
        return false;
    }
#endif

    // If optical flow is active and spatial tracking is healthy, heading is optional
    if (sensors(SENSOR_OPTICALFLOW) && positionEstimatorIsValidXY()) {
        return false;
    }

    // Otherwise we strictly require a valid heading to prevent a flyaway
#ifdef USE_GPS
    return sensors(SENSOR_GPS) && STATE(GPS_FIX);
#else
    return false;
#endif
}

bool positionEstimatorGetGpsOrigin(gpsLocation_t *out)
{
#ifdef USE_GPS
    if (!gpsArmLocationSet || out == NULL) {
        return false;
    }
    *out = armLocationGps;
    return true;
#else
    UNUSED(out);
    return false;
#endif
}
