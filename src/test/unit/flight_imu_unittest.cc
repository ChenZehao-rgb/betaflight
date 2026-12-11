/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include <cmath>

extern "C" {
    #include "platform.h"
    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/vector.h"

    #include "config/feature.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "drivers/accgyro/accgyro.h"
    #include "drivers/compass/compass.h"
    #include "drivers/sensor.h"

    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "fc/rc.h"

    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/position.h"
    #include "flight/position_estimator.h"

    #include "io/gps.h"

    #include "rx/rx.h"

    #include "pg/autopilot.h"

    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"
    #include "sensors/compass.h"
    #include "sensors/gyro.h"
    #include "sensors/sensors.h"

    void imuComputeRotationMatrix(void);
    void imuUpdateEulerAngles(void);
    void imuMahonyAHRSupdate(float dt,
                             float gx, float gy, float gz,
                             float accWeight, float ax, float ay, float az,
                             float headingErrMag, float headingErrCog,
                             const float dcmKpGain);
    float imuCalcMagErr(void);
    float imuCalcCourseErr(float courseOverGround);
    extern quaternion_t q;
    extern matrix33_t rMat;
    extern bool attitudeIsEstablished;

    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
    PG_REGISTER(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);
    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);

    PG_RESET_TEMPLATE(featureConfig_t, featureConfig,
        .enabledFeatures = 0
    );
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

const float sqrt2over2 = sqrtf(2) / 2.0f;

void quaternion_from_axis_angle(quaternion_t* q, float angle, float x, float y, float z) {
    vector3_t a = {{x, y, z}};
    vector3Normalize(&a, &a);
    q->w = cos(angle / 2);
    q->x = a.x * sin(angle / 2);
    q->y = a.y * sin(angle / 2);
    q->z = a.z * sin(angle / 2);
}

TEST(FlightImuTest, TestCalculateRotationMatrix)
{
    #define TOL 1e-6

    // No rotation
    q.w = 1.0f;
    q.x = 0.0f;
    q.y = 0.0f;
    q.z = 0.0f;

    imuComputeRotationMatrix();

    EXPECT_FLOAT_EQ(1.0f, rMat.m[NWU_N][X]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_N][Y]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_N][Z]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_W][X]);
    EXPECT_FLOAT_EQ(1.0f, rMat.m[NWU_W][Y]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_W][Z]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_U][X]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_U][Y]);
    EXPECT_FLOAT_EQ(1.0f, rMat.m[NWU_U][Z]);

    // 90 degrees around Z axis
    q.w = sqrt2over2;
    q.x = 0.0f;
    q.y = 0.0f;
    q.z = sqrt2over2;

    imuComputeRotationMatrix();

    EXPECT_NEAR(0.0f, rMat.m[NWU_N][X], TOL);
    EXPECT_NEAR(-1.0f, rMat.m[NWU_N][Y], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_N][Z], TOL);
    EXPECT_NEAR(1.0f, rMat.m[NWU_W][X], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][Y], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][Z], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_U][X], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_U][Y], TOL);
    EXPECT_NEAR(1.0f, rMat.m[NWU_U][Z], TOL);

    // 60 degrees around X axis
    q.w = 0.866f;
    q.x = 0.5f;
    q.y = 0.0f;
    q.z = 0.0f;

    imuComputeRotationMatrix();

    EXPECT_NEAR(1.0f, rMat.m[NWU_N][X], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_N][Y], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_N][Z], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][X], TOL);
    EXPECT_NEAR(0.5f, rMat.m[NWU_W][Y], TOL);
    EXPECT_NEAR(-0.866f, rMat.m[NWU_W][Z], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_U][X], TOL);
    EXPECT_NEAR(0.866f, rMat.m[NWU_U][Y], TOL);
    EXPECT_NEAR(0.5f, rMat.m[NWU_U][Z], TOL);
}

TEST(FlightImuTest, TestUpdateEulerAngles)
{
    // No rotation
    memset(&rMat, 0.0, sizeof(float) * 9);

    imuUpdateEulerAngles();

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_EQ(0, attitude.values.yaw);

    // 45 degree yaw
    memset(&rMat, 0.0, sizeof(float) * 9);
    rMat.m[NWU_N][X] = sqrt2over2;
    rMat.m[NWU_N][Y] = sqrt2over2;
    rMat.m[NWU_W][X] = -sqrt2over2;
    rMat.m[NWU_W][Y] = sqrt2over2;

    imuUpdateEulerAngles();

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_EQ(450, attitude.values.yaw);
}

TEST(FlightImuTest, TestSmallAngle)
{
    const float r1 = 0.898;
    const float r2 = 0.438;

    // given
    imuConfigMutable()->small_angle = 25;
    imuConfigure(0, 0);
    attitudeIsEstablished = true;
    quaternion_from_axis_angle(&q, DEGREES_TO_RADIANS(26), 0, 1, 0);

    // and
    memset(&rMat, 0.0, sizeof(float) * 9);

    // when
    imuComputeRotationMatrix();

    // expect
    EXPECT_FALSE(isUpright());

    // given
    rMat.m[NWU_N][X] = r1;
    rMat.m[NWU_N][Z] = r2;
    rMat.m[NWU_U][X] = -r2;
    rMat.m[NWU_U][Z] = r1;

    // when
    imuComputeRotationMatrix();

    // expect
    EXPECT_FALSE(isUpright());

    // given
    memset(&rMat, 0.0, sizeof(float) * 9);

    // when
    imuComputeRotationMatrix();

    // expect
    EXPECT_FALSE(isUpright());
}

testing::AssertionResult DoubleNearWrapPredFormat(const char* expr1, const char* expr2,
                                                  const char* abs_error_expr, const char* wrap_expr, double val1,
                                                  double val2, double abs_error, double wrap) {
    const double diff = remainder(val1 - val2, wrap);
    if (fabs(diff) <= abs_error) return testing::AssertionSuccess();

    return testing::AssertionFailure()
        << "The difference between " << expr1 << " and " << expr2 << " is "
        << diff << " (wrapped to 0 .. " << wrap_expr << ")"
        << ", which exceeds " << abs_error_expr << ", where\n"
        << expr1 << " evaluates to " << val1 << ",\n"
        << expr2 << " evaluates to " << val2 << ", and\n"
        << abs_error_expr << " evaluates to " << abs_error << ".";
}

#define EXPECT_NEAR_DEG(val1, val2, abs_error)                \
    EXPECT_PRED_FORMAT4(DoubleNearWrapPredFormat, val1, val2, \
                        abs_error, 360.0)

#define EXPECT_NEAR_RAD(val1, val2, abs_error)                \
    EXPECT_PRED_FORMAT4(DoubleNearWrapPredFormat, val1, val2, \
                        abs_error, 2 * M_PI)



class MahonyFixture : public ::testing::Test {
protected:
    vector3_t gyro;
    float accWeight;
    vector3_t acc;
    bool useMag;
    vector3_t magEF;
    float cogGain;
    float cogDeg;
    float dcmKp;
    float dt;
    void SetUp() override {
        vector3Zero(&gyro);
        accWeight = 0.0f;
	useMag = false;
	vector3Zero(&acc);
        cogGain = 0.0;   // no cog
        cogDeg  = 0.0;
        dcmKp = .25;     // default dcm_kp
        dt = 1e-2;       // 100Hz update

        imuConfigure(0, 0);
        // level, poiting north
        setOrientationAA(0, {{1,0,0}});        // identity
    }
    virtual void setOrientationAA(float angleDeg, vector3_t axis) {
        quaternion_from_axis_angle(&q, DEGREES_TO_RADIANS(angleDeg), axis.x, axis.y, axis.z);
        imuComputeRotationMatrix();
    }

    float wrap(float angle) {
        angle = fmod(angle, 360);
        if (angle < 0) angle += 360;
        return angle;
    }
    float angleDiffNorm(vector3_t *a, vector3_t* b, vector3_t weight = {{1,1,1}}) {
        vector3_t tmp;
        vector3Scale(&tmp, b, -1);
        vector3Add(&tmp, &tmp, a);
        for (int i = 0; i < 3; i++)
            tmp.v[i] *= weight.v[i];
        for (int i = 0; i < 3; i++)
            tmp.v[i] = std::remainder(tmp.v[i], 360.0);
        return vector3Norm(&tmp);
    }
    // run Mahony for some time
    // return time it took to get within 1deg from target
    float imuIntegrate(float runTime, vector3_t * target) {
        float alignTime = -1;
        for (float t = 0; t < runTime; t += dt) {
            //     if (fmod(t, 1) < dt) printf("MagBF=%.2f %.2f %.2f\n", magBF.x, magBF.y, magBF.z);
            float headingErrMag = 0;
            if (useMag) {   // not implemented yet
                headingErrMag = imuCalcMagErr();
            }
            float headingErrCog = 0;
            if (cogGain > 0) {
                headingErrCog = imuCalcCourseErr(DEGREES_TO_RADIANS(cogDeg)) * cogGain;
            }

            imuMahonyAHRSupdate(dt,
                                gyro.x, gyro.y, gyro.z,
                                accWeight, acc.x, acc.y, acc.z,
                                headingErrMag, headingErrCog,
                                dcmKp);
            imuUpdateEulerAngles();
            // if (fmod(t, 1) < dt) printf("%3.1fs - %3.1f %3.1f %3.1f\n", t, attitude.values.roll / 10.0f, attitude.values.pitch / 10.0f, attitude.values.yaw / 10.0f);
            // remember how long it took
            if (alignTime < 0) {
                vector3_t rpy = {{attitude.values.roll / 10.0f, attitude.values.pitch / 10.0f, attitude.values.yaw / 10.0f}};
                float error = angleDiffNorm(&rpy, target);
                if (error < 1)
                    alignTime = t;
            }
        }
        return alignTime;
    }
};

class YawTest: public MahonyFixture, public testing::WithParamInterface<float> {
};

TEST_F(MahonyFixture, AccWeightScalesTiltFeedbackAndPreservesGyroAndHeading)
{
    // Level attitude; specific force with +0.2 g forward makes a pitch innovation.
    const float ax = 0.2f;
    const float ay = 0.0f;
    const float az = 1.0f;
    const float magError = 0.3f;
    const float courseError = 0.2f;
    const vector3_t rates = {{0.1f, -0.2f, 0.05f}};
    for (const float weight : {0.0f, 0.25f, 1.0f}) {
        setOrientationAA(0, {{1, 0, 0}});
        imuMahonyAHRSupdate(dt, rates.x, rates.y, rates.z, weight, ax, ay, az,
                            magError, courseError, dcmKp);
        // Ratios cancel quaternion normalization for this step from the identity.
        EXPECT_NEAR(0.5f * dt * rates.x, q.x / q.w, 1e-7f);
        EXPECT_NEAR(0.5f * dt * (rates.y - dcmKp * weight * ax / sqrtf(1.0f + ax * ax)), q.y / q.w, 1e-7f);
        EXPECT_NEAR(0.5f * dt * (rates.z + dcmKp * (magError + courseError)), q.z / q.w, 1e-7f);
    }
}

TEST_P(YawTest, TestCogAlign)
{
    cogGain = 1.0;
    cogDeg = GetParam();
    const float rollDeg = 30;    // 30deg pitch forward
    setOrientationAA(rollDeg, {{0, 1, 0}});
    vector3_t expect = {{0, rollDeg, wrap(cogDeg)}};
    // integrate IMU. about 25s is enough in worst case
    float alignTime = imuIntegrate(80, &expect);

    imuUpdateEulerAngles();
    // quad stays level
    EXPECT_NEAR_DEG(attitude.values.roll / 10.0, expect.x, .1);
    EXPECT_NEAR_DEG(attitude.values.pitch / 10.0, expect.y, .1);
    // yaw is close to CoG direction
    EXPECT_NEAR_DEG(attitude.values.yaw / 10.0, expect.z, 1);  // error < 1 deg
    if (alignTime >= 0) {
        printf("[          ] Aligned to %.f deg in %.2fs\n", cogDeg, alignTime);
    }
}

TEST_P(YawTest, TestMagAlign)
{
    float initialAngle = GetParam();

    // level, rotate to param heading
    quaternion_from_axis_angle(&q, -DEGREES_TO_RADIANS(initialAngle), 0, 0, 1);
    imuComputeRotationMatrix();

    vector3_t expect = {{0, 0, 0}};    // expect zero yaw

    vector3_t magBF = {{1, 0, .5}};    // use arbitrary Z component, point north

    mag.magADC = magBF;

    useMag = true;
    // integrate IMU. about 25s is enough in worst case
    float alignTime = imuIntegrate(30, &expect);

    imuUpdateEulerAngles();
    // quad stays level
    EXPECT_NEAR_DEG(attitude.values.roll / 10.0, expect.x, .1);
    EXPECT_NEAR_DEG(attitude.values.pitch / 10.0, expect.y, .1);
    // yaw is close to north (0 deg)
    EXPECT_NEAR_DEG(attitude.values.yaw / 10.0, expect.z, 1.0);  // error < 1 deg
    if (alignTime >= 0) {
        printf("[          ] Aligned from %.f deg in %.2fs\n", initialAngle, alignTime);
    }
}

INSTANTIATE_TEST_SUITE_P(
  TestAngles, YawTest,
  ::testing::Values(
      0, 45, -45, 90, 180, 270, 720+45
      ));

static uint32_t simulated_time_us = 0;
static bool compass_usable = true;
static float gnssAccWeight = 1.0f;

TEST(FlightImuTest, MagneticHeadingRequiresRecentUsableCorrection) {
	imuInit();
	imuConfigure(0, 0);
	EXPECT_FALSE(imuIsMagHeadingValid());
	acc.isAccelUpdatedAtLeastOnce = true;
	acc.accADC = vector3_t{{0.0f, 0.0f, 1.0f}};
	mag.magADC = vector3_t{{1.0f, 0.0f, 0.5f}};
	q = quaternion_t{{1.0f, 0.0f, 0.0f, 0.0f}};
	imuComputeRotationMatrix();
	simulated_time_us = 1000;
	imuUpdateAttitude(simulated_time_us);
	EXPECT_TRUE(imuIsMagHeadingValid());
	compass_usable = false;  // Trust/calibration/readout failure from the compass subsystem.
	EXPECT_FALSE(imuIsMagHeadingValid());
	compass_usable = true;
	simulated_time_us += 100001;
	EXPECT_FALSE(imuIsMagHeadingValid());
	imuUpdateAttitude(simulated_time_us);
	EXPECT_TRUE(imuIsMagHeadingValid());
	imuInit();
	EXPECT_FALSE(imuIsMagHeadingValid());
	simulated_time_us = 0;
}

TEST(FlightImuTest, GnssAccWeightRespectsArmingConfigAndOriginalMagnitudeGate)
{
    const acc_t previousAcc = acc;
    const uint8_t previousDebug = debugMode;
    const uint8_t previousArmingFlags = armingFlags;
    const uint8_t previousSetting = imuConfig()->acc_gnss_weight;
    debugMode = DEBUG_ATTITUDE_ACC_WEIGHT;
    acc.isAccelUpdatedAtLeastOnce = true;
    acc.accADC = vector3_t{{0.0f, 0.0f, 1.0f}};
    acc.accMagnitude = 1.0f;
    gnssAccWeight = 0.25f;
    auto update = []() {
        simulated_time_us += 10000;
        imuUpdateAttitude(simulated_time_us);
        return debug[2];
    };

    imuConfigMutable()->acc_gnss_weight = true;
    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(1000, update());
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(250, update());
    imuConfigMutable()->acc_gnss_weight = false;
    EXPECT_EQ(1000, update());
    imuConfigMutable()->acc_gnss_weight = true;
    acc.accMagnitude = 1.1f;
    EXPECT_EQ(0, update());
    EXPECT_EQ(0, debug[1]);

    imuConfigMutable()->acc_gnss_weight = previousSetting;
    gnssAccWeight = 1.0f;
    armingFlags = previousArmingFlags;
    debugMode = previousDebug;
    acc = previousAcc;
}

// STUBS

extern "C" {
    extern boxBitmask_t rcModeActivationMask;
    float rcCommand[4];
    float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    gyro_t gyro;
    acc_t acc;
    mag_t mag;

    gpsSolutionData_t gpsSol;

    uint8_t debugMode;
    int16_t debug[DEBUG16_VALUE_COUNT];

    uint8_t stateFlags;
    uint16_t flightModeFlags;
    uint8_t armingFlags;

    pidProfile_t *currentPidProfile;

    uint16_t enableFlightMode(flightModeFlags_e mask) {
        return flightModeFlags |= (mask);
    }

    uint16_t disableFlightMode(flightModeFlags_e mask) {
        return flightModeFlags &= ~(mask);
    }

    bool sensors(uint32_t mask) {
        return mask & SENSOR_ACC;
    };

    uint32_t millis(void) { return 0; }
    uint32_t micros(void) { return simulated_time_us; }

    bool compassEnabledAndCalibrated(void) { return compass_usable; }
    bool compassIsHeadingFresh(void) { return compass_usable; }
    bool baroIsCalibrated(void) { return true; }
    void performBaroCalibrationCycle(void) {}
    float baroCalculateAltitude(void) { return 0; }
    bool gyroGetAccumulationAverage(float *) { return false; }
    bool accGetAccumulationAverage(float *) { return false; }
    void mixerSetThrottleAngleCorrection(int) {};
    bool gpsRescueIsRunning(void) { return false; }
    bool isFixedWing(void) { return false; }
    void pinioBoxTaskControl(void) {}
    void schedulerIgnoreTaskExecTime(void) {}
    void schedulerIgnoreTaskStateTime(void) {}
    void schedulerSetNextStateTime(timeDelta_t) {}
    bool schedulerGetIgnoreTaskExecTime() { return false; }
    float gyroGetFilteredDownsampled(int) { return 0.0f; }
    float baroUpsampleAltitude()  { return 0.0f; }
    float getBaroAltitude(void) { return 3000.0f; }
    float getRcDeflectionAbs(int) { return 0.0f; }

    void positionEstimatorInit(void) { }
    void positionEstimatorCaptureImu(void) { }
    float positionEstimatorGetAttitudeAccWeight(timeUs_t) { return gnssAccWeight; }
    void positionEstimatorUpdate(void) { }
    void positionEstimatorResetZ(void) { }
    bool positionEstimatorIsValidZ(void) { return false; }
    float positionEstimatorGetAltitudeCm(void) { return 0.0f; }
    float positionEstimatorGetAltitudeDerivative(void) { return 0.0f; }
    static positionEstimate3d_t stubEstimate = {};
    const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &stubEstimate; }
}

TEST(ImuConfig, VersionThreeRecordKeepsLegacySettingsAndDefaultsGnssWeightOff)
{
    const pgRegistry_t *reg = pgFind(PG_IMU_CONFIG);
    ASSERT_NE(nullptr, reg);
    ASSERT_EQ(3, pgVersion(reg));
    const imuConfig_t legacy = {
        .imu_dcm_kp = 1678,
        .imu_dcm_ki = 35,
        .mag_declination = -40,
        .trust_mag = true,
        .reserved = 0xff, // Old v3 padding can contain any value.
    };
    auto *config = imuConfigMutable();
    config->acc_gnss_weight = true;
    ASSERT_EQ(10u, offsetof(imuConfig_t, acc_gnss_weight));
    ASSERT_TRUE(pgLoad(reg, &legacy, offsetof(imuConfig_t, acc_gnss_weight), 3));
    EXPECT_EQ(1678, config->imu_dcm_kp);
    EXPECT_EQ(35, config->imu_dcm_ki);
    EXPECT_EQ(-40, config->mag_declination);
    EXPECT_TRUE(config->trust_mag);
    EXPECT_FALSE(config->acc_gnss_weight);

    config->acc_gnss_weight = true;
    imuConfig_t stored;
    const int storedSize = pgStore(reg, &stored, sizeof(stored));
    ASSERT_EQ(sizeof(stored), storedSize);
    pgReset(reg);
    EXPECT_FALSE(config->acc_gnss_weight);
    ASSERT_TRUE(pgLoad(reg, &stored, storedSize, 3));
    EXPECT_TRUE(config->acc_gnss_weight);
    pgReset(reg);
}

TEST(PositionConfig, ShortVersionSevenRecordKeepsLegacySettingsAndZeroDelays)
{
    const pgRegistry_t *reg = pgFind(PG_POSITION);
    ASSERT_NE(nullptr, reg);
    ASSERT_EQ(7, pgVersion(reg));
    const positionConfig_t legacy = {
        .altitude_source = ALTITUDE_SOURCE_GPS_ONLY,
        .altitude_prefer_baro = 37,
        .altitude_lpf = 415,
        .altitude_d_lpf = 512,
        .rangefinder_max_range_cm = 317,
    };
    auto *config = positionConfigMutable();
    config->gps_pos_delay_ms = 150;
    config->gps_vel_delay_ms = 300;
    config->estimator_delay_max_ms = 400;
    ASSERT_EQ(8u, offsetof(positionConfig_t, gps_pos_delay_ms));
    ASSERT_TRUE(pgLoad(reg, &legacy, offsetof(positionConfig_t, gps_pos_delay_ms), 7));
    EXPECT_EQ(ALTITUDE_SOURCE_GPS_ONLY, config->altitude_source);
    EXPECT_EQ(37, config->altitude_prefer_baro);
    EXPECT_EQ(415, config->altitude_lpf);
    EXPECT_EQ(512, config->altitude_d_lpf);
    EXPECT_EQ(317, config->rangefinder_max_range_cm);
    EXPECT_EQ(0, config->gps_pos_delay_ms);
    EXPECT_EQ(0, config->gps_vel_delay_ms);
    EXPECT_EQ(0, config->estimator_delay_max_ms);

    config->gps_pos_delay_ms = 150;
    config->gps_vel_delay_ms = 300;
    config->estimator_delay_max_ms = 400;
    positionConfig_t stored;
    const int storedSize = pgStore(reg, &stored, sizeof(stored));
    ASSERT_EQ(sizeof(stored), storedSize);
    pgReset(reg);
    EXPECT_EQ(0, config->gps_vel_delay_ms);
    ASSERT_TRUE(pgLoad(reg, &stored, storedSize, 7));
    EXPECT_EQ(150, config->gps_pos_delay_ms);
    EXPECT_EQ(300, config->gps_vel_delay_ms);
    EXPECT_EQ(400, config->estimator_delay_max_ms);
    pgReset(reg);
}
