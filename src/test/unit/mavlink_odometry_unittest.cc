#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>
extern "C" {
#include "platform.h"
#include "drivers/serial.h"
#include "fc/runtime_config.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "rx/rx.h"
#include "sensors/battery.h"
#include "build/debug.h"
#include "io/gps.h"
#include "sensors/sensors.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "telemetry/telemetry.h"
#include "telemetry/mavlink.h"
#include "telemetry/mavlink_odometry.h"
#include "telemetry/mavlink_time.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#include "common/mavlink.h"
#pragma GCC diagnostic pop
void mavlinkTestInit(serialPort_t *port);
void mavlinkTestProcess(void);
bool mavlinkTestSetInterval(uint32_t id, uint32_t ms);
void mavlinkTestTimesync(const mavlink_message_t *msg);
}

static uint32_t nowUs, freeBytes;
static bool gpsPresent;
static uint32_t sensorMask;
static uint32_t gyroSequence;
static bool voltageConfigured, currentConfigured, failsafeActive;
static batteryState_e batteryState;
static uint16_t batteryVoltage, averageCellVoltage, rssi;
static uint8_t batteryCells, batteryRemaining;
static int32_t batteryCurrent, consumedMah;
static int32_t estimatedAltitudeCm;
static fcStateSnapshot_t state;
static std::vector<std::vector<uint8_t>> writes;
static std::vector<uint32_t> writeTimes;
extern "C" {
gpsSolutionData_t gpsSol;
acc_t acc;
gyro_t gyro;
uint32_t gyroGetFilteredSequence(void) { return gyroSequence; }
attitudeEulerAngles_t attitude;
telemetryConfig_t telemetryConfig_System;
mixerConfig_t mixerConfig_System;
rxRuntimeState_t rxRuntimeState;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
uint8_t armingFlags, debugMode;
uint16_t flightModeFlags;
int16_t debug[DEBUG16_VALUE_COUNT];
bool sensors(uint32_t mask) { return ((sensorMask | (gpsPresent ? SENSOR_GPS : 0)) & mask) != 0; }
bool failsafeIsActive(void) { return failsafeActive; }
batteryState_e getBatteryState(void) { return batteryState; }
bool isBatteryVoltageConfigured(void) { return voltageConfigured; }
bool isAmperageConfigured(void) { return currentConfigured; }
uint16_t getBatteryVoltage(void) { return batteryVoltage; }
uint16_t getBatteryAverageCellVoltage(void) { return averageCellVoltage; }
uint8_t getBatteryCellCount(void) { return batteryCells; }
uint8_t calculateBatteryPercentageRemaining(void) { return batteryRemaining; }
int32_t getAmperage(void) { return batteryCurrent; }
int32_t getMAhDrawn(void) { return consumedMah; }
uint16_t getRssi(void) { return rssi; }
int32_t scaleRange(int32_t x, int32_t srcFrom, int32_t srcTo, int32_t destFrom, int32_t destTo)
{
    return (x - srcFrom) * (destTo - destFrom) / (srcTo - srcFrom) + destFrom;
}
int32_t getEstimatedAltitudeCm(void) { return estimatedAltitudeCm; }
timeUs_t micros(void) { return nowUs; }
timeMs_t millis(void) { return nowUs / 1000; }
uint32_t serialTxBytesFree(const serialPort_t *) { return freeBytes; }
void serialWriteBuf(serialPort_t *, const uint8_t *data, int count)
{
    EXPECT_LE(unsigned(count), freeBytes);
    writes.emplace_back(data, data + count);
    writeTimes.push_back(nowUs / 1000);
    freeBytes -= count;
}
const fcStateSnapshot_t *positionEstimatorGetSnapshot(void) { return &state; }
}

static fcStateSnapshot_t sample()
{
    fcStateSnapshot_t s = {};
    s.present = s.xyValid = s.zValid = s.headingValid = true;
    s.armed = s.gpsFix = s.xyEnabled = true;
    s.timeUs = 0x123456789ULL;
    s.sequence = 0x10203040;
    s.resetCounter = 0x1234;
    s.quaternion[0] = 1;
    s.position[0] = 12; s.position[1] = 23; s.position[2] = 34;
    s.velocity[0] = 2; s.velocity[1] = 3; s.velocity[2] = 4;
    s.bodyRates[0] = 90; s.bodyRates[1] = 180; s.bodyRates[2] = -45;
    s.xyObservationAgeUs = 123456;
    s.zObservationAgeUs = UINT32_MAX;
    s.sourceFlags = 17;
    s.gpsFixType = 3;
    s.trustXY = .25f; s.trustZ = .5f;
    for (int i = 0; i < 3; ++i) {
        s.positionVariance[i] = 1.25f + i;
        s.velocityVariance[i] = 2.5f + i;
    }
    return s;
}

static mavlink_message_t decode(const std::vector<uint8_t> &wire)
{
    EXPECT_EQ(0xfd, wire[0]); // Actual serialized bytes, not just message ID.
    mavlink_message_t parser = {}, msg = {};
    mavlink_status_t status = {}, result = {};
    unsigned frames = 0;
    for (auto byte : wire) {
        frames += mavlink_frame_char_buffer(&parser, &status, byte, &msg, &result) == MAVLINK_FRAMING_OK;
    }
    EXPECT_EQ(1u, frames);
    EXPECT_EQ(0, result.parse_error);
    return msg;
}

static mavlink_odometry_t roundtrip(fcStateSnapshot_t s)
{
    mavlink_message_t msg;
    mavlink_status_t status = {};
    status.flags = MAVLINK_STATUS_FLAG_OUT_MAVLINK1; // Must actively force v2.
    mavlinkPackOdometry(&msg, &status, &s);
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
    const auto size = mavlink_msg_to_send_buffer(bytes, &msg);
    auto received = decode(std::vector<uint8_t>(bytes, bytes+size));
    EXPECT_EQ(331u, received.msgid);
    mavlink_odometry_t out;
    mavlink_msg_odometry_decode(&received, &out);
    return out;
}

TEST(MavlinkOdometry, WireUnitsFramesAndUnknownCovariance)
{
    auto s = sample();
    auto o = roundtrip(s);
    EXPECT_EQ(MAV_FRAME_LOCAL_NED, o.frame_id);
    EXPECT_EQ(MAV_FRAME_BODY_FRD, o.child_frame_id);
    EXPECT_EQ(s.timeUs, o.time_usec);
    EXPECT_FLOAT_EQ(23, o.x); EXPECT_FLOAT_EQ(12, o.y); EXPECT_FLOAT_EQ(-34, o.z);
    EXPECT_FLOAT_EQ(3, o.vx); EXPECT_FLOAT_EQ(2, o.vy); EXPECT_FLOAT_EQ(-4, o.vz);
    EXPECT_NEAR(M_PI/2, o.rollspeed, 1e-6);
    EXPECT_NEAR(-M_PI, o.pitchspeed, 1e-6);
    EXPECT_NEAR(M_PI/4, o.yawspeed, 1e-6);
    EXPECT_EQ(0x34, o.reset_counter);
    EXPECT_EQ(0, o.quality);
    EXPECT_TRUE(std::isnan(o.pose_covariance[0]));
    EXPECT_TRUE(std::isnan(o.velocity_covariance[0]));
}

TEST(MavlinkOdometry, FixedHeadingsAndBodyVelocity)
{
    auto s = sample();
    s.velocity[0] = 5; s.velocity[1] = s.velocity[2] = 0;
    // East heading: internal yaw -90, wire yaw +90. East motion is forward.
    s.quaternion[0] = std::sqrt(.5f); s.quaternion[3] = -std::sqrt(.5f);
    auto o = roundtrip(s);
    EXPECT_NEAR(5, o.vx, 1e-5); EXPECT_NEAR(0, o.vy, 1e-5); EXPECT_NEAR(0, o.vz, 1e-5);
    EXPECT_NEAR(std::sqrt(.5f), o.q[3], 1e-6);
    // South heading, East motion is left.
    s.quaternion[0] = 0; s.quaternion[3] = -1;
    o = roundtrip(s);
    EXPECT_NEAR(0, o.vx, 1e-5); EXPECT_NEAR(-5, o.vy, 1e-5);
    // West heading, East motion is backwards.
    s.quaternion[0] = std::sqrt(.5f); s.quaternion[3] = std::sqrt(.5f);
    o = roundtrip(s);
    EXPECT_NEAR(-5, o.vx, 1e-5); EXPECT_NEAR(0, o.vy, 1e-5);
}

TEST(MavlinkOdometry, RollPitchAndRosFluRecovery)
{
    auto s = sample();
    // BF roll +90 -> FRD roll +90; Up velocity becomes body left.
    s.quaternion[0] = s.quaternion[1] = std::sqrt(.5f);
    s.velocity[0] = s.velocity[1] = 0; s.velocity[2] = 1;
    auto o = roundtrip(s);
    EXPECT_NEAR(std::sqrt(.5f), o.q[1], 1e-6);
    EXPECT_NEAR(-1, o.vy, 1e-5); EXPECT_NEAR(0, o.vz, 1e-5);
    // BF pitch +90 -> FRD pitch -90; Up velocity is backwards.
    s.quaternion[1] = 0; s.quaternion[2] = std::sqrt(.5f);
    o = roundtrip(s);
    EXPECT_NEAR(-std::sqrt(.5f), o.q[2], 1e-6);
    EXPECT_NEAR(-1, o.vx, 1e-5); EXPECT_NEAR(0, o.vz, 1e-5);
    // Existing ROS receiver's NED/FRD -> ENU/FLU quaternion transform.
    s = sample(); o = roundtrip(s);
    const float k = std::sqrt(.5f);
    const float rosQ[] = {k*(o.q[0]+o.q[3]), k*(o.q[1]+o.q[2]),
                         k*(o.q[1]-o.q[2]), k*(o.q[0]-o.q[3])};
    EXPECT_NEAR(k, rosQ[0], 1e-6); EXPECT_NEAR(k, rosQ[3], 1e-6); // North = ENU yaw +90.
    EXPECT_FLOAT_EQ(s.velocity[1], o.vx);
    EXPECT_FLOAT_EQ(-s.velocity[0], -o.vy); // ROS FLU left = -FRD right.
}

TEST(MavlinkOdometry, NormalizesAndRejectsUnavailableState)
{
    auto s = sample(); s.quaternion[0] = 2;
    auto o = roundtrip(s); EXPECT_FLOAT_EQ(1, o.q[0]);
    s.quaternion[0] = 0; o = roundtrip(s);
    EXPECT_EQ(-1, o.quality); EXPECT_TRUE(std::isnan(o.q[0]));
    s = sample(); s.xyValid = false;
    EXPECT_EQ(-1, roundtrip(s).quality);
    s = sample(); s.position[0] = NAN;
    EXPECT_EQ(-1, roundtrip(s).quality);
    s = sample(); s.quaternion[1] = INFINITY;
    EXPECT_EQ(-1, roundtrip(s).quality);
    s = sample(); s.bodyRates[2] = NAN;
    EXPECT_EQ(-1, roundtrip(s).quality);
}

static uint64_t le(const uint8_t *p, unsigned n)
{
    uint64_t value = 0;
    for (unsigned i = 0; i < n; ++i) value |= uint64_t(p[i]) << (8*i);
    return value;
}
static float leFloat(const uint8_t *p)
{
    uint32_t bits = le(p, 4); float f; memcpy(&f, &bits, 4); return f;
}
TEST(MavlinkHealth, VersionedLittleEndianLayoutAndUnknowns)
{
    auto s = sample(); mavlink_status_t status = {}; mavlink_message_t msg;
    mavlinkPackEstimatorHealth(&msg, &status, &s);
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN]; auto n = mavlink_msg_to_send_buffer(bytes, &msg);
    auto received = decode(std::vector<uint8_t>(bytes, bytes+n));
    mavlink_v2_extension_t h; mavlink_msg_v2_extension_decode(&received, &h);
    EXPECT_EQ(0xBF01, h.message_type);
    auto p = h.payload;
    EXPECT_EQ(1, p[0]); EXPECT_EQ(68, p[1]); EXPECT_EQ(0xf7, le(p+2, 2));
    EXPECT_EQ(s.sequence, le(p+4, 4)); EXPECT_EQ(s.resetCounter, le(p+8, 4));
    EXPECT_EQ(s.timeUs, le(p+12, 8)); EXPECT_EQ(123456u, le(p+20, 4));
    EXPECT_EQ(UINT32_MAX, le(p+24, 4)); EXPECT_FLOAT_EQ(.25f, leFloat(p+28));
    EXPECT_FLOAT_EQ(.5f, leFloat(p+32)); EXPECT_EQ(17u, le(p+36, 4)); EXPECT_EQ(3, p[40]);
    for (int i=41; i<44; ++i) EXPECT_EQ(0, p[i]);
    for (int i=0; i<3; ++i) {
        EXPECT_FLOAT_EQ(s.positionVariance[i], leFloat(p+44+4*i));
        EXPECT_FLOAT_EQ(s.velocityVariance[i], leFloat(p+56+4*i));
    }
    for (int i=68; i<249; ++i) EXPECT_EQ(0, p[i]);
    s.velocityVariance[0] = INFINITY;
    s.positionVariance[2] = -1;
    mavlinkPackEstimatorHealth(&msg, &status, &s);
    mavlink_msg_v2_extension_decode(&msg, &h);
    EXPECT_TRUE(std::isnan(leFloat(h.payload+56)));
    EXPECT_TRUE(std::isnan(leFloat(h.payload+52)));
    s.present = false; mavlinkPackEstimatorHealth(&msg, &status, &s);
    mavlink_msg_v2_extension_decode(&msg, &h);
    EXPECT_EQ(0u, le(h.payload+2, 2)); EXPECT_EQ(UINT32_MAX, le(h.payload+20, 4));
    EXPECT_TRUE(std::isnan(leFloat(h.payload+44)));
}

TEST(MavlinkScheduler, DeadlinesWrapAndSkipWithoutCatchup)
{
    uint32_t deadline = UINT32_MAX-4;
    EXPECT_FALSE(mavlinkStreamDue(UINT32_MAX-5, &deadline, 10));
    EXPECT_TRUE(mavlinkStreamDue(UINT32_MAX-4, &deadline, 10)); EXPECT_EQ(5u, deadline);
    EXPECT_TRUE(mavlinkStreamDue(1005, &deadline, 10)); EXPECT_EQ(1015u, deadline);
    EXPECT_FALSE(mavlinkStreamDue(1005, &deadline, 10));
    EXPECT_FALSE(mavlinkStreamDue(1005, &deadline, UINT32_MAX));
}

class MavlinkTransport : public ::testing::Test {
protected:
    serialPort_t port = {};
    void SetUp() override {
        nowUs = 0; freeBytes = 256; writes.clear(); writeTimes.clear(); state = sample();
        gpsPresent = false; gpsSol = {}; attitude = {}; estimatedAltitudeCm = 0;
        sensorMask = 0; voltageConfigured = currentConfigured = failsafeActive = false;
        acc = {}; gyro = {}; ++gyroSequence; // Keep the mock producer sequence monotonic across tests.
        batteryState = BATTERY_NOT_PRESENT; batteryVoltage = averageCellVoltage = rssi = 0;
        batteryCells = batteryRemaining = 0; batteryCurrent = consumedMah = 0;
        armingFlags = flightModeFlags = 0; mixerConfig_System = {}; mixerConfig_System.mixerMode = MIXER_QUADX;
        rxRuntimeState = {}; std::memset(rcData, 0, sizeof(rcData));
        telemetryConfig_System = {}; telemetryConfig_System.mavlink_position_rate = 2;
        state.sequence = 0; state.present = false;
        mavlinkTestInit(&port);
    }
    void tick(unsigned ms, bool update = true, bool resetBuffer = true) {
        nowUs = ms*1000;
        if (resetBuffer) freeBytes = 256;
        if (update && ms%10 == 0) { state.present = true; ++state.sequence; state.timeUs = mavlinkTimeUs(nowUs); }
        mavlinkTestProcess();
    }
    std::vector<mavlink_message_t> messages(uint32_t id) {
        std::vector<mavlink_message_t> result;
        for (const auto &wire : writes) {
            const auto m = decode(wire);
            if (m.msgid == id) result.push_back(m);
        }
        return result;
    }
    std::vector<uint32_t> times(uint32_t id) {
        std::vector<uint32_t> result;
        for (unsigned i = 0; i < writes.size(); ++i) {
            if (decode(writes[i]).msgid == id) result.push_back(writeTimes[i]);
        }
        return result;
    }
};

TEST_F(MavlinkTransport, ImuSnapshotUsesAcquisitionTimeSiUnitsAndFrdAxes)
{
    sensorMask = SENSOR_ACC;
    ASSERT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(105, 2));
    nowUs = 1234;
    acc.dev.acc_1G_rec = 1.0f / 2048;
    acc.accADC.x = 2048; acc.accADC.y = -1024; acc.accADC.z = 4096;
    gyro.gyroADCf[0] = 90; gyro.gyroADCf[1] = -180; gyro.gyroADCf[2] = 45;
    ++gyroSequence;
    const auto acquisitionTime = mavlinkTimeUs(nowUs);
    mavlinkCaptureImu();
    // Later changes must not alter the captured sample.
    acc.accADC.x = 0; gyro.gyroADCf[0] = 0;
    tick(2, false);
    auto frames = messages(105);
    ASSERT_EQ(1u, frames.size());
    mavlink_highres_imu_t imu;
    mavlink_msg_highres_imu_decode(&frames[0], &imu);
    EXPECT_EQ(acquisitionTime, imu.time_usec);
    EXPECT_FLOAT_EQ(9.80665f, imu.xacc); EXPECT_FLOAT_EQ(4.903325f, imu.yacc);
    EXPECT_FLOAT_EQ(-19.6133f, imu.zacc);
    EXPECT_NEAR(M_PI / 2, imu.xgyro, 1e-6); EXPECT_NEAR(M_PI, imu.ygyro, 1e-6);
    EXPECT_NEAR(-M_PI / 4, imu.zgyro, 1e-6);
    EXPECT_EQ(0x3f, imu.fields_updated); EXPECT_EQ(0, imu.id);
    EXPECT_EQ(0, imu.xmag); EXPECT_EQ(0, imu.ymag); EXPECT_EQ(0, imu.zmag);
    EXPECT_EQ(0, imu.abs_pressure); EXPECT_EQ(0, imu.diff_pressure);
    EXPECT_EQ(0, imu.pressure_alt); EXPECT_EQ(0, imu.temperature);
    tick(4, false);
    EXPECT_EQ(1u, messages(105).size()); // Never retransmit a held snapshot.
    mavlinkCaptureImu(); // New acceleration with the same filtered gyro sample.
    tick(6, false);
    frames = messages(105);
    ASSERT_EQ(2u, frames.size());
    EXPECT_EQ(7, mavlink_msg_highres_imu_get_fields_updated(&frames.back()));
}

TEST_F(MavlinkTransport, ImuDefaultOffConfigRateAndRuntimeDisableRestore)
{
    sensorMask = SENSOR_ACC;
    mavlinkCaptureImu();
    tick(20, false);
    EXPECT_TRUE(messages(105).empty());
    telemetryConfig_System.mavlink_imu_rate = 100;
    ASSERT_TRUE(mavlinkTestSetInterval(105, 0));
    tick(29, false); EXPECT_TRUE(messages(105).empty());
    tick(30, false); EXPECT_EQ(1u, messages(105).size());
    ASSERT_TRUE(mavlinkTestSetInterval(105, UINT32_MAX));
    mavlinkCaptureImu(); tick(40, false);
    EXPECT_EQ(1u, messages(105).size());
    ASSERT_TRUE(mavlinkTestSetInterval(105, 0));
    tick(50, false); EXPECT_EQ(2u, messages(105).size());
    telemetryConfig_System.mavlink_imu_rate = 0;
    ASSERT_TRUE(mavlinkTestSetInterval(105, 0));
    mavlinkCaptureImu(); tick(60, false);
    EXPECT_EQ(2u, messages(105).size());
    ASSERT_TRUE(mavlinkTestSetInterval(105, 1)); // Positive command enables; clamps to 2 ms.
    tick(61, false); EXPECT_EQ(2u, messages(105).size());
    tick(62, false); EXPECT_EQ(3u, messages(105).size());
    sensorMask = 0;
    mavlinkCaptureImu(); tick(64, false);
    EXPECT_EQ(3u, messages(105).size());
}

TEST_F(MavlinkTransport, Imu500HzAlongsideFusedStateAndStandardTelemetry)
{
    telemetryConfig_System.mavlink_imu_rate = 500;
    telemetryConfig_System.mavlink_extended_status_rate = telemetryConfig_System.mavlink_rc_channels_rate = 25;
    telemetryConfig_System.mavlink_extra2_rate = 2; telemetryConfig_System.mavlink_extra3_rate = 1;
    sensorMask = SENSOR_ACC;
    mavlinkTestInit(&port);
    for (unsigned ms = 0; ms <= 5000; ++ms) {
        nowUs = ms * 1000;
        ++gyroSequence;
        mavlinkCaptureImu();
        if (ms) freeBytes = std::min(256u, freeBytes + ms * 92160 / 1000 - (ms - 1) * 92160 / 1000);
        tick(ms, true, false);
    }
    EXPECT_EQ(2499u, messages(105).size()); // First deadline is 2 + 1 ms.
    EXPECT_EQ(500u, mavlinkGetTelemetryStats()->odometryFrames);
    EXPECT_EQ(249u, mavlinkGetTelemetryStats()->healthFrames);
    EXPECT_EQ(0u, mavlinkGetTelemetryStats()->droppedFrames);
    const auto frames = messages(105);
    for (unsigned i = 1; i < frames.size(); ++i) {
        EXPECT_EQ(2000u, mavlink_msg_highres_imu_get_time_usec(&frames[i]) -
                         mavlink_msg_highres_imu_get_time_usec(&frames[i - 1]));
    }
}

TEST_F(MavlinkTransport, ImuCongestionDropsWholeFrameAndKeepsUpdateFlags)
{
    sensorMask = SENSOR_ACC;
    ASSERT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(105, 2));
    ++gyroSequence;
    mavlinkCaptureImu();
    freeBytes = 10;
    tick(2, false, false);
    EXPECT_TRUE(writes.empty());
    EXPECT_EQ(1u, mavlinkGetTelemetryStats()->droppedFrames);
    freeBytes = 256;
    mavlinkTestProcess();
    EXPECT_TRUE(writes.empty()); // No immediate retry or catch-up burst.
    tick(4, false);
    const auto frames = messages(105);
    ASSERT_EQ(1u, frames.size());
    EXPECT_EQ(0x3f, mavlink_msg_highres_imu_get_fields_updated(&frames[0]));
}

TEST_F(MavlinkTransport, RestoredDefaultsAndInitialPhases)
{
    telemetryConfig_System.mavlink_extended_status_rate = 2;
    telemetryConfig_System.mavlink_rc_channels_rate = 1;
    telemetryConfig_System.mavlink_extra2_rate = 2;
    telemetryConfig_System.mavlink_extra3_rate = 1;
    mavlinkTestInit(&port);
    for (unsigned ms = 0; ms <= 2007; ++ms) tick(ms);
    EXPECT_EQ((std::vector<uint32_t>{503, 1003, 1503, 2003}), times(1));
    EXPECT_EQ(times(1), times(2)); // SYSTEM_TIME accompanies SYS_STATUS.
    EXPECT_EQ((std::vector<uint32_t>{1004, 2004}), times(35));
    EXPECT_EQ((std::vector<uint32_t>{506, 1006, 1506, 2006}), times(0));
    EXPECT_EQ((std::vector<uint32_t>{1007, 2007}), times(147));
    EXPECT_EQ(0u, mavlinkGetTelemetryStats()->droppedFrames);
}

TEST_F(MavlinkTransport, RcReportsEightEffectiveChannelsIncludingArmAndAuto)
{
    rxRuntimeState.channelCount = 12;
    for (unsigned i = 0; i < 12; ++i) rcData[i] = 1100 + 50 * i;
    rcData[4] = 1900; rcData[7] = 2000; // ARM CH5, AUTO CH8.
    rssi = RSSI_MAX_VALUE;
    ASSERT_TRUE(mavlinkTestSetInterval(35, 10));
    tick(10, false);
    auto list = messages(35);
    ASSERT_EQ(1u, list.size());
    mavlink_rc_channels_raw_t rc;
    mavlink_msg_rc_channels_raw_decode(&list[0], &rc);
    EXPECT_EQ(10u, rc.time_boot_ms); EXPECT_EQ(0, rc.port); EXPECT_EQ(254, rc.rssi);
    const uint16_t channels[] = {rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw,
        rc.chan5_raw, rc.chan6_raw, rc.chan7_raw, rc.chan8_raw};
    for (unsigned i = 0; i < 8; ++i) EXPECT_EQ(rcData[i], channels[i]);
    rxRuntimeState.channelCount = 4;
    tick(20, false);
    list = messages(35);
    ASSERT_EQ(2u, list.size());
    mavlink_msg_rc_channels_raw_decode(&list.back(), &rc);
    EXPECT_EQ(1100, rc.chan1_raw); EXPECT_EQ(1250, rc.chan4_raw);
    EXPECT_EQ(0, rc.chan5_raw); EXPECT_EQ(0, rc.chan8_raw);
}

TEST_F(MavlinkTransport, SystemStatusPreservesBaselineMasksBatteryAndSystemTime)
{
    sensorMask = SENSOR_MAG | SENSOR_BARO; gpsPresent = true;
    batteryState = BATTERY_OK; voltageConfigured = currentConfigured = true;
    batteryVoltage = 2400; batteryCurrent = 1234; batteryRemaining = 73;
    ASSERT_TRUE(mavlinkTestSetInterval(1, 10));
    tick(10, false);
    auto list = messages(1);
    ASSERT_EQ(1u, list.size());
    mavlink_sys_status_t sys;
    mavlink_msg_sys_status_decode(&list.back(), &sys);
    EXPECT_EQ(35843u | 4100u | 8200u | 16416u, sys.onboard_control_sensors_present);
    EXPECT_EQ(sys.onboard_control_sensors_present, sys.onboard_control_sensors_enabled);
    EXPECT_EQ(sys.onboard_control_sensors_present & 1023u, sys.onboard_control_sensors_health);
    EXPECT_EQ(0, sys.load); EXPECT_EQ(24000, sys.voltage_battery);
    EXPECT_EQ(1234, sys.current_battery); EXPECT_EQ(73, sys.battery_remaining);
    auto clocks = messages(2);
    ASSERT_EQ(1u, clocks.size());
    mavlink_system_time_t clock;
    mavlink_msg_system_time_decode(&clocks.back(), &clock);
    EXPECT_EQ(10u, clock.time_boot_ms); EXPECT_EQ(0u, clock.time_unix_usec);
    batteryState = BATTERY_NOT_PRESENT;
    tick(20, false);
    list = messages(1);
    mavlink_msg_sys_status_decode(&list.back(), &sys);
    EXPECT_EQ(0, sys.voltage_battery); EXPECT_EQ(-1, sys.current_battery);
    EXPECT_EQ(100, sys.battery_remaining); // Original SYS_STATUS absent-battery default.
}

TEST_F(MavlinkTransport, BatteryPreservesUnitsCellModesAndUnknownSentinels)
{
    voltageConfigured = currentConfigured = true;
    batteryVoltage = 2400; averageCellVoltage = 400; batteryCells = 6;
    batteryCurrent = 1234; consumedMah = 456; batteryRemaining = 73;
    ASSERT_TRUE(mavlinkTestSetInterval(147, 10));
    tick(10, false);
    auto list = messages(147);
    ASSERT_EQ(1u, list.size());
    mavlink_battery_status_t b;
    mavlink_msg_battery_status_decode(&list.back(), &b);
    EXPECT_EQ(24000, b.voltages[0]);
    for (unsigned i = 1; i < 10; ++i) EXPECT_EQ(UINT16_MAX, b.voltages[i]);
    EXPECT_EQ(1234, b.current_battery); EXPECT_EQ(456, b.current_consumed);
    EXPECT_EQ(73, b.battery_remaining); EXPECT_EQ(INT16_MAX, b.temperature);
    EXPECT_EQ(-1, b.energy_consumed);
    telemetryConfig_System.report_cell_voltage = true;
    tick(20, false);
    list = messages(147); mavlink_msg_battery_status_decode(&list.back(), &b);
    for (unsigned i = 0; i < 10; ++i) EXPECT_EQ(i < 6 ? 4000 : UINT16_MAX, b.voltages[i]);
    for (unsigned i = 0; i < 4; ++i) EXPECT_EQ(0, b.voltages_ext[i]);
    batteryCells = 14;
    tick(30, false);
    list = messages(147); mavlink_msg_battery_status_decode(&list.back(), &b);
    for (unsigned i = 0; i < 10; ++i) EXPECT_EQ(4000, b.voltages[i]);
    for (unsigned i = 0; i < 4; ++i) EXPECT_EQ(4000, b.voltages_ext[i]);
    voltageConfigured = currentConfigured = false;
    tick(40, false);
    list = messages(147); mavlink_msg_battery_status_decode(&list.back(), &b);
    for (unsigned i = 0; i < 10; ++i) EXPECT_EQ(UINT16_MAX, b.voltages[i]);
    for (unsigned i = 0; i < 4; ++i) EXPECT_EQ(0, b.voltages_ext[i]);
    EXPECT_EQ(-1, b.current_battery); EXPECT_EQ(-1, b.current_consumed);
    EXPECT_EQ(-1, b.battery_remaining);
}

TEST_F(MavlinkTransport, HeartbeatReportsDisarmedArmedAndFailsafe)
{
    ASSERT_TRUE(mavlinkTestSetInterval(0, 10));
    for (unsigned ms : {10u, 20u, 30u}) {
        armingFlags = ms == 10 ? 0 : ARMED;
        failsafeActive = ms == 30;
        tick(ms, false);
    }
    auto list = messages(0);
    ASSERT_EQ(3u, list.size());
    for (unsigned i = 0; i < list.size(); ++i) {
        mavlink_heartbeat_t h;
        mavlink_msg_heartbeat_decode(&list[i], &h);
        EXPECT_EQ(MAV_TYPE_QUADROTOR, h.type); EXPECT_EQ(MAV_AUTOPILOT_GENERIC, h.autopilot);
        EXPECT_EQ(i != 0, bool(h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED));
        EXPECT_EQ(i == 0 ? MAV_STATE_STANDBY : i == 1 ? MAV_STATE_ACTIVE : MAV_STATE_CRITICAL, h.system_status);
    }
}

TEST_F(MavlinkTransport, RestoredStreamsClampDisableRestoreSkipAndDropWithoutRetry)
{
    const unsigned ids[] = {0, 1, 35, 147};
    ASSERT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    for (auto id : ids) ASSERT_TRUE(mavlinkTestSetInterval(id, 1));
    tick(9, false);
    EXPECT_TRUE(writes.empty());
    tick(10, false);
    for (auto id : ids) EXPECT_EQ(1u, messages(id).size());
    for (auto id : ids) ASSERT_TRUE(mavlinkTestSetInterval(id, UINT32_MAX));
    tick(20, false);
    for (auto id : ids) EXPECT_EQ(1u, messages(id).size());
    for (auto id : ids) ASSERT_TRUE(mavlinkTestSetInterval(id, 0)); // Config rates are zero.
    tick(30, false);
    for (auto id : ids) EXPECT_EQ(1u, messages(id).size());
    telemetryConfig_System.mavlink_extended_status_rate = telemetryConfig_System.mavlink_rc_channels_rate = 25;
    telemetryConfig_System.mavlink_extra2_rate = telemetryConfig_System.mavlink_extra3_rate = 25;
    for (auto id : ids) ASSERT_TRUE(mavlinkTestSetInterval(id, 0));
    tick(69, false);
    for (auto id : ids) EXPECT_EQ(1u, messages(id).size());
    tick(70, false);
    for (auto id : ids) EXPECT_EQ(2u, messages(id).size());
    nowUs = 350000; freeBytes = 10;
    mavlinkTestProcess(); // Missed slots produce one attempt each, no burst or partial frame.
    for (auto id : ids) EXPECT_EQ(2u, messages(id).size());
    EXPECT_EQ(5u, mavlinkGetTelemetryStats()->droppedFrames); // SYS_STATUS also attempts SYSTEM_TIME.
    freeBytes = 256; mavlinkTestProcess();
    tick(389, false);
    for (auto id : ids) EXPECT_EQ(2u, messages(id).size());
    tick(390, false);
    for (auto id : ids) EXPECT_EQ(3u, messages(id).size());
}

TEST_F(MavlinkTransport, RcAndStatus25HzFit921600BufferAlongsideFusedState)
{
    telemetryConfig_System.mavlink_extended_status_rate = telemetryConfig_System.mavlink_rc_channels_rate = 25;
    telemetryConfig_System.mavlink_extra2_rate = 2; telemetryConfig_System.mavlink_extra3_rate = 1;
    gpsPresent = true;
    mavlinkTestInit(&port);
    for (unsigned ms = 0; ms <= 5000; ++ms) {
        // 921600 baud, 8N1, 256-byte TX capacity; no instantaneous full-buffer reset.
        if (ms) freeBytes = std::min(256u, freeBytes + ms * 92160 / 1000 - (ms - 1) * 92160 / 1000);
        tick(ms, true, false);
    }
    const auto stats = mavlinkGetTelemetryStats();
    EXPECT_EQ(500u, stats->odometryFrames); EXPECT_EQ(249u, stats->healthFrames);
    EXPECT_EQ(0u, stats->droppedFrames);
    EXPECT_EQ(124u, messages(35).size()); EXPECT_EQ(124u, messages(1).size());
    EXPECT_EQ(9u, messages(0).size()); EXPECT_EQ(4u, messages(147).size());
}
TEST_F(MavlinkTransport, Actual100And50HzWithIdleSlotOrigin)
{
    for (unsigned ms=0; ms<=1000; ++ms) tick(ms);
    const auto stats = mavlinkGetTelemetryStats();
    EXPECT_EQ(100u, stats->odometryFrames); EXPECT_EQ(49u, stats->healthFrames); // First health deadline 25ms.
    EXPECT_EQ(0u, stats->droppedFrames);
    unsigned odo=0, health=0, origin=0;
    uint64_t previous=0; int previousSeq=-1;
    for (const auto &wire : writes) {
        auto msg=decode(wire);
        if (previousSeq >= 0) { EXPECT_EQ(uint8_t(previousSeq+1), msg.seq); }
        previousSeq=msg.seq;
        if (msg.msgid == 331) {
            mavlink_odometry_t o; mavlink_msg_odometry_decode(&msg, &o);
            EXPECT_GT(o.time_usec, previous); previous=o.time_usec; ++odo;
        } else {
            EXPECT_EQ(248u, msg.msgid);
            if (mavlink_msg_v2_extension_get_message_type(&msg) == 0xBF02) ++origin;
            else { EXPECT_EQ(0xBF01, mavlink_msg_v2_extension_get_message_type(&msg)); ++health; }
        }
    }
    EXPECT_EQ(100u, odo); EXPECT_EQ(49u, health); EXPECT_EQ(1u, origin);
    for (auto id : {2,24,30,65,74,137}) EXPECT_FALSE(mavlinkTestSetInterval(id,10));
    EXPECT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    const auto count=stats->odometryFrames;
    for (unsigned ms=1001; ms<=1100; ++ms) tick(ms);
    EXPECT_EQ(count, stats->odometryFrames);
    EXPECT_TRUE(mavlinkTestSetInterval(331,0));
    for (unsigned ms=1101; ms<=1200; ++ms) tick(ms);
    EXPECT_EQ(count+10, stats->odometryFrames);
}

TEST_F(MavlinkTransport, GlobalPositionRestoresGpsFieldsAndMillisecondTimeAtConfiguredRate)
{
    gpsPresent = true;
    gpsSol.llh.lat = -275000001; gpsSol.llh.lon = 1530000002;
    gpsSol.llh.altCm = 12345; estimatedAltitudeCm = -234;
    gpsSol.velned.velN = -123; gpsSol.velned.velE = 456; gpsSol.velned.velD = -78;
    attitude.values.yaw = 3599;
    for (unsigned ms = 0; ms <= 1602; ++ms) tick(ms);
    unsigned count = 0;
    for (const auto &wire : writes) {
        const auto msg = decode(wire);
        if (msg.msgid != MAVLINK_MSG_ID_GLOBAL_POSITION_INT) continue;
        mavlink_global_position_int_t p;
        mavlink_msg_global_position_int_decode(&msg, &p);
        EXPECT_EQ(502u + 500u * count, p.time_boot_ms);
        EXPECT_EQ(-275000001, p.lat); EXPECT_EQ(1530000002, p.lon);
        EXPECT_EQ(123450, p.alt); EXPECT_EQ(-2340, p.relative_alt);
        EXPECT_EQ(-123, p.vx); EXPECT_EQ(456, p.vy); EXPECT_EQ(-78, p.vz);
        EXPECT_EQ(35990, p.hdg);
        ++count;
    }
    EXPECT_EQ(3u, count);
    EXPECT_EQ(160u, mavlinkGetTelemetryStats()->odometryFrames);
    EXPECT_EQ(79u, mavlinkGetTelemetryStats()->healthFrames);
    EXPECT_EQ(0u, mavlinkGetTelemetryStats()->droppedFrames);
}

TEST_F(MavlinkTransport, GlobalPositionRequiresGpsSensor)
{
    ASSERT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    tick(502, false);
    EXPECT_TRUE(writes.empty());
    gpsPresent = true;
    tick(1002, false);
    ASSERT_EQ(1u, writes.size());
    EXPECT_EQ(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, decode(writes[0]).msgid);
}

TEST_F(MavlinkTransport, GlobalPositionIntervalDisableRestoreAndZeroConfig)
{
    telemetryConfig_System.mavlink_position_rate = 0;
    mavlinkTestInit(&port);
    ASSERT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    gpsPresent = true;
    tick(100, false);
    EXPECT_TRUE(writes.empty());
    ASSERT_TRUE(mavlinkTestSetInterval(33, 1)); // Clamp to 10ms, even with zero config rate.
    tick(109, false); EXPECT_TRUE(writes.empty());
    tick(110, false); ASSERT_EQ(1u, writes.size());
    tick(120, false); ASSERT_EQ(2u, writes.size());
    ASSERT_TRUE(mavlinkTestSetInterval(33, UINT32_MAX));
    tick(200, false); EXPECT_EQ(2u, writes.size());
    ASSERT_TRUE(mavlinkTestSetInterval(33, 0)); // Restore disabled config.
    tick(300, false); EXPECT_EQ(2u, writes.size());
    telemetryConfig_System.mavlink_position_rate = 10;
    ASSERT_TRUE(mavlinkTestSetInterval(33, 0));
    tick(399, false); EXPECT_EQ(2u, writes.size());
    tick(400, false); ASSERT_EQ(3u, writes.size());
    EXPECT_EQ(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, decode(writes.back()).msgid);
}

TEST_F(MavlinkTransport, GlobalPositionCongestionDropsWholeFrameWithoutImmediateRetry)
{
    ASSERT_TRUE(mavlinkTestSetInterval(331, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    ASSERT_TRUE(mavlinkTestSetInterval(33, 10));
    gpsPresent = true; nowUs = 10000; freeBytes = 10;
    mavlinkTestProcess();
    EXPECT_TRUE(writes.empty());
    EXPECT_EQ(1u, mavlinkGetTelemetryStats()->droppedFrames);
    tick(11, false); EXPECT_TRUE(writes.empty());
    tick(20, false); ASSERT_EQ(1u, writes.size());
    EXPECT_EQ(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, decode(writes[0]).msgid);
}
TEST_F(MavlinkTransport, CongestionDropsWholeFrameAndDoesNotReplay)
{
    state.present=true; state.sequence=1000; nowUs=10000; state.timeUs=mavlinkTimeUs(nowUs);
     freeBytes=10; mavlinkTestProcess();
    EXPECT_TRUE(writes.empty()); EXPECT_EQ(1u, mavlinkGetTelemetryStats()->droppedFrames);
    nowUs=20000; freeBytes=256; mavlinkTestProcess();
    EXPECT_TRUE(writes.empty()); // Same sample is not retried.
    nowUs=30000; ++state.sequence; state.timeUs=mavlinkTimeUs(nowUs); mavlinkTestProcess();
    ASSERT_EQ(1u,writes.size()); EXPECT_EQ(331u,decode(writes[0]).msgid);
}
TEST_F(MavlinkTransport, StaleStateNeverGetsNewTimestamp)
{
    state.present=true; state.sequence=2000; nowUs=50000; state.timeUs=mavlinkTimeUs(nowUs)-50000;
     freeBytes=256; mavlinkTestProcess();
    EXPECT_EQ(1u,mavlinkGetTelemetryStats()->staleStates);
    EXPECT_EQ(0u,mavlinkGetTelemetryStats()->odometryFrames);
    EXPECT_EQ(uint32_t(0),uint32_t(state.timeUs));
}
TEST_F(MavlinkTransport, TimesyncUsesSameBootEpochAndEchoesRequest)
{
    mavlink_message_t req; mavlink_msg_timesync_pack(42,11,&req,0,123456789,1,1);
    nowUs=123456; freeBytes=256;
    const auto expected=mavlinkTimeUs(nowUs);
    mavlinkTestTimesync(&req);
    ASSERT_EQ(1u,writes.size()); auto msg=decode(writes[0]);
    mavlink_timesync_t ts; mavlink_msg_timesync_decode(&msg,&ts);
    EXPECT_EQ(expected*1000,uint64_t(ts.tc1)); EXPECT_EQ(123456789,ts.ts1);
    EXPECT_EQ(42,ts.target_system); EXPECT_EQ(11,ts.target_component);
    mavlinkTestTimesync(&msg); EXPECT_EQ(1u,writes.size());
}

TEST_F(MavlinkTransport, ProducerJustAfterDeadlineDoesNotLoseTenMillisecondSlot)
{
    // Alternate phase around deadlines: a sample appears at 11ms, then 20ms,
    // then 31ms. Holding the due slot must preserve each distinct sample.
    state.sequence=3000;
    for (unsigned ms=1; ms<=1001; ++ms) {
        nowUs=ms*1000; freeBytes=256;
        if (ms%20==11 || ms%20==0) {
            state.present=true; ++state.sequence; state.timeUs=mavlinkTimeUs(nowUs);
        }
        mavlinkTestProcess();
    }
    EXPECT_EQ(100u,mavlinkGetTelemetryStats()->odometryFrames);
}

TEST(MavlinkOrigin, FullIdentityAndTruncatedZeroTail)
{
    auto s = sample();
    s.xyOriginValid = s.gpsZOriginValid = true;
    s.originLatitude = -123456789; s.originLongitude = 1800000000;
    s.longitudeScale = .75f; s.gpsAltitudeOffsetCm = 0;
    s.resetCounter = 0xfedcba98;
    mavlink_message_t msg;
    mavlink_status_t status = {};
    mavlinkPackGeographicOrigin(&msg, &status, &s);
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
    const auto n = mavlink_msg_to_send_buffer(bytes, &msg);
    auto received = decode(std::vector<uint8_t>(bytes, bytes+n));
    EXPECT_LT(received.len, 37); // Z offset and reserved trailing zeros truncated.
    mavlink_v2_extension_t v; mavlink_msg_v2_extension_decode(&received, &v);
    EXPECT_EQ(0xBF02, v.message_type);
    EXPECT_EQ(1, v.payload[0]); EXPECT_EQ(32, v.payload[1]);
    EXPECT_EQ(3u, le(v.payload+2, 2));
    EXPECT_EQ(s.resetCounter, le(v.payload+4, 4)); EXPECT_EQ(s.timeUs, le(v.payload+8, 8));
    EXPECT_EQ(uint32_t(s.originLatitude), le(v.payload+16, 4));
    EXPECT_EQ(uint32_t(s.originLongitude), le(v.payload+20, 4));
    EXPECT_FLOAT_EQ(.75f, leFloat(v.payload+24)); EXPECT_FLOAT_EQ(0, leFloat(v.payload+28));
    s.present = false;
    mavlinkPackGeographicOrigin(&msg, &status, &s);
    mavlink_msg_v2_extension_decode(&msg, &v);
    EXPECT_EQ(0u, le(v.payload+2, 2));
}

TEST_F(MavlinkTransport, OriginChangesArePromptAnd248DisableCoversBothTypes)
{
    tick(10); tick(11);
    writes.clear();
    state.gpsZOriginValid = true;
    tick(12);
    ASSERT_EQ(1u, writes.size());
    auto received = decode(writes[0]);
    EXPECT_EQ(0xBF02, mavlink_msg_v2_extension_get_message_type(&received));
    EXPECT_TRUE(mavlinkTestSetInterval(248, UINT32_MAX));
    writes.clear(); ++state.resetCounter;
    for (unsigned ms = 13; ms <= 1200; ++ms) tick(ms);
    for (const auto &wire : writes) EXPECT_EQ(331u, decode(wire).msgid);
}
