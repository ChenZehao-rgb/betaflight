#include <stdint.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "fc/runtime_config.h"
#include "io/gps.h"
#include "flight/position_estimator.h"
}

#include "gtest/gtest.h"

extern "C" {
uint8_t stateFlags = 0;
uint8_t armingFlags = 0;
uint16_t flightModeFlags = 0;
uint8_t debugMode = 0;
int16_t debug[DEBUG16_VALUE_COUNT];
static uint32_t fakeMillis = 10000;
uint32_t millis(void) { return fakeMillis; }
uint32_t micros(void) { return fakeMillis * 1000; }
void serialWrite(serialPort_t *, uint8_t) {}
static std::vector<gpsSolutionData_t> capturedPositions, capturedVelocities;
static std::vector<uint32_t> capturedPositionTow, capturedVelocityTow;
void positionEstimatorCaptureGps(const gpsSolutionData_t *solution, bool position, bool horizontal, bool vertical, uint32_t tow)
{
    if (position) {
        capturedPositions.push_back(*solution);
        capturedPositionTow.push_back(tow);
    }
    if (horizontal || vertical) {
        capturedVelocities.push_back(*solution);
        capturedVelocityTow.push_back(tow);
    }
}
}

static unsigned feedFrame(const std::string &frame) {
	unsigned updates = 0;
	for (unsigned char c : frame) updates += gpsNewFrame(c);
	return updates;
}

static std::string makeNmea(const std::string &body) {
	unsigned checksum = 0;
	for (unsigned char c : body) checksum ^= c;
	char suffix[8];
	std::snprintf(suffix, sizeof(suffix), "*%02X\r\n", checksum);
	return "$" + body + suffix;
}

static std::string makeGga(const std::string &height, const std::string &hemisphere = "N") {
	return makeNmea("GNGGA,123519,4145.659999," + hemisphere + ",12326.531510,E,4,24,0.6," + height + ",M,0.0,M,,");
}

static std::string makeAgrica(const std::string &north, const std::string &east, const std::string &up,
                             const std::string &status = "0", const std::string &header = "AGRICA,97,GPS,FINE,2190,363942000,0,0,18,12") {
	std::vector<std::string> fields(55, "0");
	fields[0] = "GNSS";
	fields[23] = north;
	fields[24] = east;
	fields[25] = up;
	fields[54] = status;
	std::string body = header + ";";
	for (unsigned i = 0; i < fields.size(); ++i) {
		if (i) body += ',';
		body += fields[i];
	}
	uint32_t crc = 0;
	for (unsigned char c : body) {
		crc ^= c;
		for (unsigned bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
	}
	char suffix[16];
	std::snprintf(suffix, sizeof(suffix), "*%08x\r\n", crc);
	return "#" + body + suffix;
}

static std::string makeUbx(uint8_t id, const std::vector<uint8_t> &payload) {
	std::string frame{"\xb5\x62", 2};
	frame += char(1);
	frame += char(id);
	frame += char(payload.size() & 255);
	frame += char(payload.size() >> 8);
	for (uint8_t b : payload) frame += char(b);
	uint8_t a = 0, b = 0;
	for (unsigned i = 2; i < frame.size(); ++i) {
		a += uint8_t(frame[i]);
		b += a;
	}
	frame += char(a);
	frame += char(b);
	return frame;
}

static void putInt32(std::vector<uint8_t> *payload, unsigned offset, int32_t value) {
	for (unsigned i = 0; i < 4; ++i) (*payload)[offset + i] = uint32_t(value) >> (8 * i);
}

class GpsNmeaTest : public ::testing::Test {
protected:
	void SetUp() override {
		gpsConfigMutable()->provider = GPS_NMEA;
		fakeMillis = 10000;
		gpsSetFixState(false);
		std::memset(&gpsSol, 0, sizeof(gpsSol));
		feedFrame(makeGga("40.5"));
		gpsHasNewVerticalVelocity(&_stamp);
		capturedPositions.clear();
		capturedVelocities.clear();
		capturedPositionTow.clear();
		capturedVelocityTow.clear();
	}
	bool takeVelocity() { return gpsHasNewVerticalVelocity(&_stamp); }

private:
	uint16_t _stamp = 0;
};

TEST_F(GpsNmeaTest, GgaPreservesCoordinatePrecisionAndCentimetreHeight) {
	EXPECT_EQ(1u, feedFrame(makeGga("40.567")));
	EXPECT_EQ(417609999, gpsSol.llh.lat);
	EXPECT_EQ(1234421918, gpsSol.llh.lon);
	EXPECT_EQ(4056, gpsSol.llh.altCm);
	EXPECT_EQ(1u, feedFrame(makeGga("40.5")));
	EXPECT_EQ(4050, gpsSol.llh.altCm);
	EXPECT_EQ(1u, feedFrame(makeGga("40")));
	EXPECT_EQ(4000, gpsSol.llh.altCm);
	EXPECT_EQ(1u, feedFrame(makeGga("-12.34", "S")));
	EXPECT_EQ(-1234, gpsSol.llh.altCm);
	EXPECT_EQ(-417609999, gpsSol.llh.lat);
	EXPECT_FALSE(takeVelocity());  // GGA has no vertical speed field.
}

TEST_F(GpsNmeaTest, BadGgaChecksumOrHeightDoesNotPublishNewAltitude) {
	auto broken = makeGga("45.678");
	broken[broken.find("45.678")] = '9';
	EXPECT_EQ(0u, feedFrame(broken));
	EXPECT_EQ(4050, gpsSol.llh.altCm);
	for (const auto &height : {"", "-", "bad", "1.2.3", "21474836.48"}) {
		EXPECT_EQ(0u, feedFrame(makeGga(height)));
		EXPECT_EQ(4050, gpsSol.llh.altCm);
	}
}

TEST_F(GpsNmeaTest, GgaAndGsaPreserveDopScaleForShortDecimalFields) {
	feedFrame(makeGga("40.5"));
	EXPECT_EQ(60, gpsSol.dop.hdop);
	feedFrame(makeNmea("GNGSA,A,3" + std::string(13, ',') + "0.9,0.6,1.2"));
	EXPECT_EQ(90, gpsSol.dop.pdop);
	EXPECT_EQ(60, gpsSol.dop.hdop);
	EXPECT_EQ(120, gpsSol.dop.vdop);
	feedFrame(makeNmea("GNGSA,A,3" + std::string(13, ',') + "1,0,2.345"));
	EXPECT_EQ(100, gpsSol.dop.pdop);
	EXPECT_EQ(0, gpsSol.dop.hdop);
	EXPECT_EQ(234, gpsSol.dop.vdop);
}

TEST_F(GpsNmeaTest, AgricaCommitsAtomicallyAtTerminatorWithNedSigns) {
	const auto frame = makeAgrica("1.234", "-2.345", "0.567");
	EXPECT_EQ(0u, feedFrame(frame.substr(0, frame.size() - 2)));
	EXPECT_EQ(0, gpsSol.velned.velN);
	EXPECT_FALSE(takeVelocity());
	EXPECT_EQ(0u, feedFrame("\r\n"));
	EXPECT_EQ(123, gpsSol.velned.velN);
	EXPECT_EQ(-235, gpsSol.velned.velE);
	EXPECT_EQ(-57, gpsSol.velned.velD);
	EXPECT_TRUE(takeVelocity());
	EXPECT_FALSE(takeVelocity());
}

TEST_F(GpsNmeaTest, ValidZeroAndRepeatedGgaDoNotInventNewVelocity) {
	feedFrame(makeAgrica("0.0000", "0", "-0.0000"));
	EXPECT_TRUE(takeVelocity());
	EXPECT_EQ(0, gpsSol.velned.velD);
	for (unsigned i = 0; i < 10; ++i) {
		feedFrame(makeGga("40.5"));
		EXPECT_FALSE(takeVelocity());
	}
}

TEST_F(GpsNmeaTest, AgricaEpochNeedsFineGpsTimeAndInRangeUnsignedMilliseconds)
{
    gpsSol.acc.sAcc = 120; // An accuracy figure from another provider is stale.
    feedFrame(makeAgrica("1", "2", "3"));
    ASSERT_EQ(1u, capturedVelocityTow.size());
    EXPECT_EQ(363942000u, capturedVelocityTow.back());
    EXPECT_EQ(0u, capturedVelocities.back().acc.sAcc);
    for (const auto *header : {"AGRICA", "AGRICA,97,GPS,UNKNOWN,2190,100", "AGRICA,97,BDS,FINE,2190,100",
            "AGRICA,97,GPS,FINE,65536,100", "AGRICA,97,GPS,FINE,2190,-1", "AGRICA,97,GPS,FINE,2190,",
            "AGRICA,97,GPS,FINE,2190,100.5", "AGRICA,97,GPS,FINE,2190,604800000",
            "AGRICA,97,GPS,FINE,2190,9999999999999"}) {
        const auto before = capturedVelocityTow.size();
        feedFrame(makeAgrica("1", "2", "3", "0", header));
        ASSERT_EQ(before + 1, capturedVelocityTow.size()) << header;
        EXPECT_EQ(POSITION_GPS_TOW_UNKNOWN, capturedVelocityTow.back()) << header;
    }
    feedFrame(makeAgrica("1", "2", "3", "0", "AGRICA,97,GPS,FINE,2191,0"));
    EXPECT_EQ(0u, capturedVelocityTow.back());
    auto corruptHeader = makeAgrica("1", "2", "3");
    corruptHeader[corruptHeader.find("363942000")] = '4';
    const auto before = capturedVelocityTow.size();
    feedFrame(corruptHeader);
    EXPECT_EQ(before, capturedVelocityTow.size());
}

TEST_F(GpsNmeaTest, InvalidSolutionInvalidatesUnconsumedVelocityWithoutFakeZero) {
	feedFrame(makeAgrica("1", "2", "3"));
	feedFrame(makeAgrica("0", "0", "0", "1"));
	EXPECT_FALSE(takeVelocity());
	EXPECT_EQ(-300, gpsSol.velned.velD);
	feedFrame(makeAgrica("0", "0", "0"));
	EXPECT_TRUE(takeVelocity());
}

TEST_F(GpsNmeaTest, BadCrcAndTruncatedOrMalformedFramesDoNotCommit) {
	feedFrame(makeAgrica("1", "2", "3"));
	ASSERT_TRUE(takeVelocity());
	auto bad = makeAgrica("4", "5", "6");
	bad[bad.find('*') + 1] = bad[bad.find('*') + 1] == '0' ? '1' : '0';
	feedFrame(bad);
	EXPECT_FALSE(takeVelocity());
	EXPECT_EQ(-300, gpsSol.velned.velD);
	feedFrame(makeAgrica("4", "5", "6").substr(0, 100));
	feedFrame(makeGga("40.5"));
	EXPECT_FALSE(takeVelocity());
	for (const auto &up : {"", "bad", "1x", "1.2.3", "400", "123456789012345678901234567890"}) {
		feedFrame(makeAgrica("4", "5", up));
		EXPECT_FALSE(takeVelocity());
		EXPECT_EQ(-300, gpsSol.velned.velD);
	}
	feedFrame(makeAgrica("4", "5", "6"));
	EXPECT_TRUE(takeVelocity());
}

TEST_F(GpsNmeaTest, VelocityTimeoutAndFixLossDoNotReplayCachedSamples) {
	feedFrame(makeAgrica("1", "2", "3"));
	fakeMillis += 2500;
	EXPECT_FALSE(takeVelocity());
	feedFrame(makeAgrica("1", "2", "3"));
	gpsSetFixState(false);
	gpsSetFixState(true);
	EXPECT_FALSE(takeVelocity());
	feedFrame(makeAgrica("1", "2", "3"));
	EXPECT_TRUE(takeVelocity());
}

TEST_F(GpsNmeaTest, IndependentClientsAndMillisWrapKeepVelocityIdentity) {
	uint16_t other = 0;
	gpsHasNewVerticalVelocity(&other);
	fakeMillis = UINT32_MAX - 100;
	feedFrame(makeAgrica("1", "2", "3"));
	fakeMillis = 50;
	EXPECT_TRUE(takeVelocity());
	EXPECT_TRUE(gpsHasNewVerticalVelocity(&other));
	EXPECT_FALSE(gpsHasNewVerticalVelocity(&other));
}

TEST_F(GpsNmeaTest, UbxPvtProvidesCheckedVerticalVelocityAndRejectsBadFix) {
	gpsConfigMutable()->provider = GPS_UBLOX;
	std::vector<uint8_t> payload(92, 0);
	payload[20] = 3;
	payload[21] = 1;
	putInt32(&payload, 56, -1230);  // NAV-PVT mm/s Down -> -123 cm/s.
	EXPECT_EQ(1u, feedFrame(makeUbx(7, payload)));
	EXPECT_EQ(-123, gpsSol.velned.velD);
	EXPECT_TRUE(takeVelocity());
	payload[21] = 0;
	feedFrame(makeUbx(7, payload));
	EXPECT_FALSE(takeVelocity());
}

TEST_F(GpsNmeaTest, UbxVelnedMarksNewSpeedWithoutRepeatedPositionUpdates) {
	gpsConfigMutable()->provider = GPS_UBLOX;
	gpsSetFixState(true);
	std::vector<uint8_t> payload(36, 0);
	putInt32(&payload, 12, 75);
	putInt32(&payload, 28, 24); // NAV-VELNED sAcc cm/s.
	feedFrame(makeUbx(0x12, payload));
	EXPECT_EQ(75, gpsSol.velned.velD);
	EXPECT_EQ(240u, gpsSol.acc.sAcc);
	EXPECT_TRUE(takeVelocity());
	EXPECT_FALSE(takeVelocity());
	putInt32(&payload, 28, -1); // All bits set: saturate without overflow.
	feedFrame(makeUbx(0x12, payload));
	EXPECT_EQ(UINT32_MAX, gpsSol.acc.sAcc);
}

TEST_F(GpsNmeaTest, GgaAndAgricaPublishSeparateObservations)
{
    EXPECT_EQ(1u, feedFrame(makeGga("12.34")));
    EXPECT_EQ(0u, feedFrame(makeAgrica("1.0", "2.0", "3.0")));
    EXPECT_EQ(1u, feedFrame(makeGga("23.45")));
    ASSERT_EQ(2u, capturedPositions.size());
    ASSERT_EQ(1u, capturedVelocities.size());
    EXPECT_EQ(1234, capturedPositions[0].llh.altCm);
    EXPECT_EQ(2345, capturedPositions[1].llh.altCm);
    EXPECT_EQ(200, capturedVelocities[0].velned.velE);
    EXPECT_EQ(-300, capturedVelocities[0].velned.velD);
}

TEST_F(GpsNmeaTest, UbxLegacyPositionAndVelocityKeepIndependentReceiverEpochs)
{
    gpsConfigMutable()->provider = GPS_UBLOX;
    std::vector<uint8_t> status(16);
    status[4] = 3; // 3D fix
    status[5] = 1; // valid fix
    feedFrame(makeUbx(0x03, status));

    std::vector<uint8_t> position(28);
    putInt32(&position, 0, 1200);
    putInt32(&position, 4, 1230000);
    feedFrame(makeUbx(0x02, position));

    std::vector<uint8_t> velocity(36);
    putInt32(&velocity, 0, 1300);
    putInt32(&velocity, 8, 600);
    const auto frame = makeUbx(0x12, velocity);
    feedFrame(frame.substr(0, frame.size() - 1)); // No velocity before checksum B.
    ASSERT_EQ(1u, capturedPositions.size());
    EXPECT_TRUE(capturedVelocities.empty());
    feedFrame(frame.substr(frame.size() - 1));
    ASSERT_EQ(1u, capturedVelocities.size());
    EXPECT_EQ(1200u, capturedPositionTow[0]);
    EXPECT_EQ(1300u, capturedVelocityTow[0]);
    EXPECT_EQ(1230000, capturedPositions[0].llh.lon);
    EXPECT_EQ(600, capturedVelocities[0].velned.velE);
}


TEST_F(GpsNmeaTest, UbxShortPvtAndVelnedDoNotReusePriorPayload)
{
    gpsConfigMutable()->provider = GPS_UBLOX;
    std::vector<uint8_t> pvt(92);
    pvt[20] = 3;
    pvt[21] = 1;
    EXPECT_EQ(1u, feedFrame(makeUbx(0x07, pvt)));
    EXPECT_EQ(0u, feedFrame(makeUbx(0x07, {0, 0, 0, 0})));
    EXPECT_EQ(0u, feedFrame(makeUbx(0x12, {0, 0, 0, 0})));
    EXPECT_EQ(1u, capturedPositions.size());
    EXPECT_EQ(1u, capturedVelocities.size());
}
