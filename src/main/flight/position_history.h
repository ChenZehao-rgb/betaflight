/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "common/vector.h"
#include "flight/imu.h"

#define POSITION_IMU_HISTORY_SIZE 64

// Right endpoint of (timeUs - dtUs, timeUs]. The earth-frame acceleration
// is computed once with the attitude from this navigation sample.
typedef struct positionImuSample_s {
    uint64_t timeUs;
    uint32_t dtUs;
    vector3_t accelBody;
    vector3_t accelENU;
    quaternion_t attitude;
    vector3_t gyroBody;
    bool armed;
    bool headingValid;
    bool magHeadingFresh;
} positionImuSample_t;

typedef struct positionImuHistory_s {
    positionImuSample_t samples[POSITION_IMU_HISTORY_SIZE];
    uint8_t oldest;
    uint8_t count;
} positionImuHistory_t;

static inline void positionImuHistoryReset(positionImuHistory_t *history)
{
    history->oldest = 0;
    history->count = 0;
}

static inline const positionImuSample_t *positionImuHistoryAt(const positionImuHistory_t *history, unsigned index)
{
    return &history->samples[(history->oldest + index) % POSITION_IMU_HISTORY_SIZE];
}

static inline const positionImuSample_t *positionImuHistoryNewest(const positionImuHistory_t *history)
{
    return positionImuHistoryAt(history, history->count - 1);
}

// Caller checks that the KF has finished any interval that will be evicted.
static inline void positionImuHistoryPush(positionImuHistory_t *history, const positionImuSample_t *sample)
{
    history->samples[(history->oldest + history->count) % POSITION_IMU_HISTORY_SIZE] = *sample;
    if (history->count == POSITION_IMU_HISTORY_SIZE) {
        history->oldest = (history->oldest + 1) % POSITION_IMU_HISTORY_SIZE;
    } else {
        ++history->count;
    }
}
