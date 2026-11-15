# Betaflight fused-state MAVLink protocol

Version: BF_ESTIMATOR_HEALTH_V1 (unchanged), BF_GEOGRAPHIC_ORIGIN_V1 added 2026-11-01.
Base: `2026.6.1` / `6dbc4218fd6bc33bf16ea32c670304d4f89321d5`.
Local branch: `mavlink_odometry`.
Selective reference: `mavlink-HZ-prompt` / `c213bef857c8a5921c5c538c9c51995e66273411`.

## Link and periodic messages

Dedicated UART: **921600 baud, 8N1, MAVLink 2**, sysid 1, component AUTOPILOT1.
BAUD_AUTO selects 921600; existing explicit baud rates remain respected. Configure
the actual telemetry UART using CLI `serial` with its board-specific identifier.
The CLI permits 921600 for telemetry. This work does not connect/configure a board.

| ID | Message | Default | Minimum requested interval |
|---|---|---|---|
| 331 | ODOMETRY | 100 Hz | 10000 us |
| 248 | V2_EXTENSION, message_type 0xBF01 | 50 Hz | 20000 us |
| 248 | V2_EXTENSION, message_type 0xBF02 | 1 Hz + mapping changes | fixed, see below |
| 105 | HIGHRES_IMU (USE_ACC builds) | `mavlink_imu_rate` (factory default 0; disabled) | 2000 us |
| 33 | GLOBAL_POSITION_INT (USE_GPS builds) | `mavlink_pos_rate` (factory default 2 Hz; 0 disables) | 10000 us |
| 1 | SYS_STATUS | `mavlink_ext_status_rate` (factory default 2 Hz) | 10000 us |
| 2 | SYSTEM_TIME | accompanies each SYS_STATUS attempt | no independent periodic interval |
| 35 | RC_CHANNELS_RAW | `mavlink_rc_chan_rate` (factory default 1 Hz) | 10000 us |
| 0 | HEARTBEAT | `mavlink_extra2_rate` (factory default 2 Hz) | 10000 us |
| 147 | BATTERY_STATUS | `mavlink_extra3_rate` (factory default 1 Hz) | 10000 us |

`MAV_CMD_SET_MESSAGE_INTERVAL` supports IDs 331, 248, 0, 1, 35, 147, with USE_ACC, 105, and with USE_GPS, 33. Negative disables; zero
restores default; positive selects an interval clamped to the minimum. For ID 248,
the requested interval applies to health; disabling 248 disables both private
types. Origin cadence remains fixed at 1 Hz plus mapping/validity changes. There
is only one ID-248 stream-table entry and no subtype-specific interval command. Positive
intervals above the minimum are rounded down to whole milliseconds. Nonfinite and
excessive values are denied. `mavlink_pos_rate` controls the default interval of
GLOBAL_POSITION_INT only; a positive interval command can enable ID 33 even when
that config rate is zero. The restored standard messages likewise support positive
interval requests while their config rates are zero. All rate settings in the table
accept 0 to disable their default stream. `mavlink_extra1_rate` remains inactive;
other removed IDs cannot be re-enabled.

TIMESYNC/PING, COMMAND_ACK, capability/version/mode queries, and existing command/
Mission processing remain. HEARTBEAT, SYSTEM_TIME and MISSION_CURRENT are available
through MAV_CMD_REQUEST_MESSAGE. MISSION_SET_CURRENT still responds with the cursor;
Mission transfer retries and waypoint-reached events remain. MISSION_CURRENT has
no periodic broadcast. Periodic HEARTBEAT is restored for GCS discovery, alongside
standard RC, system and battery telemetry. Actual QGC/hardware compatibility remains
to be tested. MSP control and query support are retained.

Removed periodic senders: GPS_RAW_INT, GPS_GLOBAL_ORIGIN, HOME_POSITION, ATTITUDE,
VFR_HUD and MISSION_CURRENT. Reference SCALED_PRESSURE and GPS snapshot
hooks/configuration were not ported. Sensor drivers are retained.

## Optional HIGHRES_IMU (restored 2026-11-13)

`mavlink_imu_rate` accepts 0..500 Hz; 0 disables the default stream. For example:

```text
set mavlink_imu_rate = 100
save
```

Use `set mavlink_imu_rate = 0` followed by `save` to disable it persistently.
The setting is appended to telemetry PG v6; existing configuration bytes are
preserved, and older records load with the new rate defaulting to zero.
This requires a USE_ACC/USE_TELEMETRY_MAVLINK build, an enabled telemetry link,
and a detected accelerometer. ID 105 supports the existing runtime interval
commands: negative disables, zero restores the saved CLI rate, and a positive
interval enables it even if that rate is zero. The minimum interval is 2 ms;
other messages retain their existing minimum intervals. The scheduler uses whole
milliseconds: CLI interval is `max(1000 / rate, 2)` using integer division, so
rates such as 100/250/500 Hz map exactly to 10/4/2 ms, while arbitrary settings
are quantized. Sampling rate, task load and available TX space limit delivery.

The implementation selectively ports the `mavlink-HZ-prompt` IMU snapshot and
filtered-gyro sequence hooks. Successful accelerometer reads capture values after
alignment, calibration/trims and accelerometer filtering, along with the latest
filtered gyro values. `time_usec` is the capture time in the same extended 64-bit
FC boot epoch as ODOMETRY/TIMESYNC, rather than the later transmission time. Gyro
and accelerometer acquisition are not hardware synchronized. Each snapshot is
sent at most once after a successful enqueue; the stream never repeats a held
sample to fill its configured rate.

Acceleration is converted to m/s² using `acc_1G_rec * 9.80665`; filtered gyro is
converted from degrees/s to rad/s. Both use body FRD `(x, -y, -z)`. Acceleration
includes gravity (specific force), rather than gravity-compensated navigation
acceleration. `fields_updated` always marks the three acceleration fields and
marks the three gyro fields only when their filter sequence changed since the
last successful IMU enqueue. Magnetometer, pressure, altitude and temperature
are zero with their update bits clear; sensor ID is 0.

The IMU stream follows ODOMETRY/health in the stream table, with a 1 ms initial
phase. It shares the existing nonblocking whole-frame write/drop policy; missed
slots do not create catch-up bursts. A full TX buffer drops that attempt until
the next interval. No estimator or controller calculations are changed.

Validation (2026-11-13): 68 GCC unit tests passed across transport/codec, clock,
parameter groups, gyro, attitude, Mission and MSP override suites. The 256-byte
921600/8N1 TX model sustained 500 Hz IMU, 100 Hz ODOMETRY and 50 Hz health alongside
25 Hz RC/status and default heartbeat/battery with no dropped frames. Legacy
44-byte telemetry records preserved their bytes and loaded the new rate as zero;
the new rate survived a store/load round trip. IFLIGHT_BLITZ_H7_PRO and
MAVLink-enabled SITL builds passed. SITL measured IMU 100.538/250.452/501.383 Hz
for 100/250/500 Hz targets using capture timestamps; runtime disable/restore,
2 ms clamp, SI/FRD fields, unique timestamps and existing command/TIMESYNC checks
passed. ODOMETRY/health retained the harness's 95..105/45..55 Hz ranges under
high-rate IMU load. Local TCP SITL and the TX model do not establish physical UART
delivery or flight behaviour; no board was flashed.

## Standard telemetry (restored 2026-11-13)

Field sources and units follow base `6dbc4218f`. RC_CHANNELS_RAW carries the first
eight `rcData` channels (the same effective values returned by MSP_RC), with zero
for channels beyond `rxRuntimeState.channelCount`, port 0 and RSSI scaled to 0..254.
It includes CH5 ARM and CH8 AUTO used by the current local ROS configuration. The
first four channels may reflect MSP override; these are not exclusively physical
receiver samples. CH9 and above are not exported by this message. Its timestamp is
`millis()` at send time, not the physical RX acquisition time or evidence of RX health.

SYS_STATUS preserves the original sensor masks, zero load/error placeholders and
battery fields. It is **not equivalent to MSP_STATUS_EX**: it does not export its
complete mode bits, arming-disable reasons or profile indices. The original absent-
battery defaults remain voltage 0, current -1 and remaining 100; do not interpret
the last value as proof of a connected, charged battery. SYSTEM_TIME accompanies
SYS_STATUS and remains available on demand, with no independent periodic interval.

BATTERY_STATUS preserves pack-voltage versus average-cell reporting controlled by
`report_cell_voltage`, voltage in mV, current in cA, consumed charge in mAh and
remaining percentage. Unknown voltage entries use UINT16_MAX (extension entries 0),
unknown current/consumption/remaining use -1 and unknown temperature uses INT16_MAX.
Cell values are average-cell estimates, not individual measured cell voltages.
HEARTBEAT retains the existing vehicle type, mode, armed and failsafe mapping.

Initial phase offsets are SYS_STATUS 3 ms, RC 4 ms, HEARTBEAT 6 ms and battery 7 ms;
ODOMETRY/health remain first in the stream table. Whole-frame nonblocking writes
and skipped missed deadlines apply to all restored streams. Factory RC is still
only 1 Hz; before a later ROS migration, configure the desired rate, for example
`set mavlink_rc_chan_rate = 25` and `set mavlink_ext_status_rate = 25`. No ROS nodes,
authority checks, FC config validation or MSP query policy are changed by this work.

Validation (2026-11-13): 24 MAVLink transport/codec tests, 1 clock test, 10 Mission
tests and 2 MSP override tests passed with GCC (37 total). The 256-byte TX model at
921600/8N1 retained 100 Hz ODOMETRY and 50 Hz health with RC/status configured at
25 Hz, without dropped frames. IFLIGHT_BLITZ_H7_PRO and MAVLink-enabled SITL builds
passed. SITL defaults measured RC 1.005 Hz, SYS_STATUS 2.010 Hz, HEARTBEAT 2.011 Hz
and battery 1.006 Hz; default-load ODOMETRY/health measured 99.090/50.246 Hz.
Requested 25 Hz RC/status measured 25.165/25.144 Hz, while ODOMETRY/health remained
within the harness's 95..105/45..55 Hz acceptance ranges. RC values matched MSP_RC,
including CH5 low and CH8 high; disable/restore, removed-message denial, capabilities,
clock-rate changes and TIMESYNC checks passed. Congestion is covered by the unit
TX-buffer model, not physical UART measurement. No hardware flash, QGC session or
flight validation was performed.

## GLOBAL_POSITION_INT fields (restored 2026-11-12)

ID 33 restores the field sources from base `6dbc4218`, gated on
`sensors(SENSOR_GPS)`. Latitude/longitude are `gpsSol.llh.lat/lon` in degE7;
MSL altitude is `gpsSol.llh.altCm * 10` in mm; relative altitude is
`getEstimatedAltitudeCm() * 10` in mm. Velocity is `gpsSol.velned` in world N/E/D
cm/s, and heading is `attitude.values.yaw * 10` in centidegrees. These geographic
fields retain the original GPS semantics; they are not the fused ODOMETRY state.
As in the base sender, sensor presence alone permits sending; this message does
not certify a valid/current GPS fix or carry GPS sample age.

`time_boot_ms` uses `millis()` at send time, correcting the base sender's use of
`micros()` in this millisecond field. It is a 32-bit boot timestamp, not UTC or
the ODOMETRY estimator epoch. Initial scheduling adds a 2 ms phase offset to avoid
the normal ODOMETRY/health deadlines. The existing whole-frame, nonblocking TX
check also applies to this message; congestion drops the attempt until its next
deadline. ODOMETRY and health remain first in the scheduling order.

Restoration validation (2026-11-12): `mavlink_odometry_unittest` 17 passed and
`mavlink_time_unittest` 1 passed with GCC. `make IFLIGHT_BLITZ_H7_PRO -j4` and
the MAVLink-enabled SITL build below passed. The updated SITL harness passed
with `mavlink_pos_rate = 10`: GLOBAL_POSITION_INT 10.000 Hz, ODOMETRY 98.891 Hz,
health 50.147 Hz; GPS field/time checks, disable/restore, existing command checks
and TIMESYNC passed. `git diff --check` passed. The firmware build includes the
working tree's pre-existing GPS parser edits. No board was flashed; local TCP
SITL does not establish physical UART rates or flight behaviour.

## ODOMETRY fields

| Field | Meaning |
|---|---|
| time_usec | 64-bit FC boot us, start of the completed position-estimator update |
| frame_id | MAV_FRAME_LOCAL_NED (1) |
| child_frame_id | MAV_FRAME_BODY_FRD (12) |
| x,y,z | North, East, Down position, m |
| q[4] | Normalized w,x,y,z, BODY_FRD → LOCAL_NED rotation |
| vx,vy,vz | Fused velocity rotated into BODY_FRD, m/s |
| rollspeed,pitchspeed,yawspeed | Filtered controller gyro, BODY_FRD rad/s |
| reset_counter | Low 8 bits of full reset count |
| estimator_type | MAV_ESTIMATOR_TYPE_AUTOPILOT |
| quality | 0 when snapshot, XY, Z, heading and finite state are available; -1 otherwise |
| pose_covariance / velocity_covariance | Entire matrix unknown: element 0 NaN, remaining elements also NaN |

There is no calibrated 1–100 quality score. Trust is not calibrated accuracy. The
estimator lacks attitude/rate covariance, so no complete 6x6 covariance can be
reported. Actual translational diagonals are provided in health. This uses the
[MAVLink ODOMETRY unknown covariance/quality semantics](https://mavlink.io/en/messages/common.html#ODOMETRY).

Position and velocity exclusively come from `positionEstimatorGetEstimate()` after
the original Kalman update, scaled by 0.01 from cm/cm/s. ENU→NED is `[N,E,-U]`.
No raw GPS values substitute for the posterior. `getQuaternion()` gives BF body→NWU;
conjugating its rotation with diag(1,-1,-1) gives wire `[w,x,-y,-z]`. This matches
reference ATTITUDE (roll,-pitch,heading). Velocity is `R_NED_FRD^T * [vN,vE,-vU]`,
not world-frame NED velocity. Filtered `gyro.gyroADCf` maps `[gx,-gy,-gz]` and converts
degrees/s→rad/s. The headfree/display quaternion is not used.

ROS recovers ENU position `[wire.y,wire.x,-wire.z]`, and BODY_FLU velocity/rates
`[wire.x,-wire.y,-wire.z]`. Rotate body velocity with the recovered attitude when
world ENU velocity is needed. Existing ROS quaternion convention is:

```
k = sqrt(0.5)
q_ENU_FLU = [k*(w+z), k*(x+y), k*(x-y), k*(w-z)]
```

Tests cover North/East/South/West, roll/pitch, fixed motion directions, rates and
normalization. The paired Agilicious ROS receiver decodes ODOMETRY/health and the
origin extension below; it dispatches private subtypes before health validation.

## Snapshot and clock boundaries

`positionEstimatorUpdate()` remains at TASK_ALTITUDE_RATE_HZ=100. It records the
update epoch before prediction/correction and publishes a snapshot at completion.
Position, velocity, covariance, trust and validity belong to that update. Attitude
and filtered gyro are the latest scheduler samples read at completion, **not
interpolated or hardware synchronized** with each other or GPS/barometer/IMU. V1
does not encode their individual sensor ages. Time denotes an estimator epoch,
not GPS/UTC/hardware-sample time or UART send time.

Producer/consumer run in the cooperative FC scheduler, not interrupts. The read-only
snapshot is valid until the next update/reset; concurrent readers require additional
synchronization. The MAVLink task never runs filters or resamples sensors. Each
ODOMETRY sequence is attempted once; absent, duplicate or >20ms-old state is skipped.
A congested frame is dropped, never queued. Health continues with the same sequence/
time if no state update occurs. Receivers must reject old state timestamps.

`mavlinkTimeUs()` extends unsigned 32-bit micros to a shared 64-bit boot epoch.
Estimator and TIMESYNC use the same clock. TIMESYNC tc1 is FC nanoseconds; ts1 echoes
the request. Cooperative sampling must occur at least once every 2^32 us (~71.6min),
as the estimator/active telemetry task normally provide. Power cycles reset the
clock. Tests cover repeated micros wraps and exact TIMESYNC epoch agreement.

ROS must track a boot session, reset timesync on reboot/reconnect/time regression,
and clear references when reset_counter changes. A reconnect starts a new receiver
session even if a reboot cannot be distinguished from cable interruption. Counters
are not unique boot identifiers.

## BF_GEOGRAPHIC_ORIGIN_V1

Unused private subtype **0xBF02** is allocated for the native FC mapping, without
changing health 0xBF01 or its 68-byte layout. Standard V2_EXTENSION targets are
zero. The first 32 payload bytes are used; bytes 32..248 are zero. All fields are
little-endian; floats are IEEE-754 binary32. MAVLink2 may trim any trailing zero
bytes (including a zero altitude offset); decoders restore those bytes before
checking version/length. Unknown flags, nonzero reserved tail, malformed numerics
or version/length are rejected by the paired receiver, independently of health.

| Offset | Type | Meaning |
|---|---|---|
| 0 | uint8 | version=1 |
| 1 | uint8 | payload_length=32 |
| 2 | uint16 | bit0 XY origin valid; bit1 GPS Z baseline valid; other bits zero |
| 4 | uint32 | complete resetCounter |
| 8 | uint64 | completed snapshot timeUs, FC boot microseconds |
| 16 | int32 | armLocationGps.lat, degE7, north positive |
| 20 | int32 | armLocationGps.lon, degE7, east positive |
| 24 | float32 | actual getGpsCosLat(), dimensionless |
| 28 | float32 | independent gpsAltOffsetCm, MSL centimetres |

These fields are captured inside `captureState()` with the completed estimator
update. Sending never reads live home/GPS or recomputes latitude cosine. Zero
latitude/longitude/altitude are valid when their flags are set. A missing XY or
GPS Z baseline is represented by a clear flag; numeric placeholders are unusable.
No origin frame is sent while the completed snapshot is absent.

GPS XY measurements use `GPS_distance2d(&armLocationGps, &gpsSol.llh, ...)`.
The scale is set by GPS home updates and may differ from cos(arm latitude).
Before the next estimator update, a changed scale of an already valid mapping
calls the existing `stateReset()`; filters, capture rules and fusion weights are
unchanged. Existing EnableXY/ResetXY/late capture/ResetZ reset events remain.
Initial GPS Z baseline acquisition adds no reset. If another reset already
invalidated the snapshot, scale capture belongs to that existing reset.

Native mapping, in metres and degrees:

```
K = double(EARTH_ANGLE_TO_CM) * GPS_DEGREES_DIVIDER * 0.01
E = wrap_to_plus_minus_180(lon - lon0) * K * longitude_scale
N = (lat - lat0) * K
U = altitude_msl - gpsAltOffsetCm * 0.01
```

`io/gps.h` currently defines `(111.3195f * 1000 * 100 / 10000000L)`;
its binary32 value is 1.1131949424743652 cm/degE7, so K is
111319.49424743652 m/degree (approximately 111319.5). ROS subtracts in double,
then wraps longitude; it does not reproduce overflowing signed int32 subtraction.
No AUTO yaw, declination or body rotation is applied.

The hardware source default is UBLOX (`pg/gps.c`); UBX NAV-PVT hMSL and NAV-POSLLH
altitudeMslMm populate `gpsSol.llh.altCm`. SITL uses GPS_VIRTUAL, supplied by the
Gazebo geographic altitude. The default altitude source permits GPS Z alongside
barometer Z (`ALTITUDE_SOURCE_DEFAULT`, baro preference 100). Persisted board CLI
can override these defaults and was not read from hardware. BARO_ONLY or other
configurations without a captured GPS Z offset cannot support MSL goals; local
control remains available. This mapping aligns coordinate definitions, not GNSS
MSL or fused-altitude absolute accuracy. No fusion setting is changed here.

The existing nonblocking scheduler attempts origin only on slots where no
periodic stream was due, at 1 Hz and promptly after mapping/validity changes.
Successful send records the snapshot and next 1-second deadline; UART congestion
retries metadata on a later idle slot, with no queued state/control messages.
ODOMETRY keeps priority and health retains its 5 ms stagger.

## BF_ESTIMATOR_HEALTH_V1

Standard [V2_EXTENSION](https://mavlink.io/en/messages/common.html#V2_EXTENSION),
message_type **0xBF01**, target network/system/component zero. Payload array: 249
bytes, first 68 used, remainder zero. MAVLink2 trims trailing zeros on wire; generated
decoders restore zeros. Verify BOTH message_type and inner version/length. Integers
and IEEE-754 float32 are little endian, serialized without unaligned struct casts.

| Offset | Type | Field |
|---|---|---|
| 0 | uint8 | version=1 |
| 1 | uint8 | payload_length=68 |
| 2 | uint16 | flags |
| 4 | uint32 | state_sequence |
| 8 | uint32 | reset_counter |
| 12 | uint64 | state_time_usec |
| 20 | uint32 | xy_observation_age_us |
| 24 | uint32 | z_observation_age_us |
| 28 | float32 | trust_xy |
| 32 | float32 | trust_z |
| 36 | uint32 | source_flags |
| 40 | uint8 | gps_fix_type |
| 41 | uint8[3] | reserved=0 |
| 44 | float32[3] | position_variance_m2, East/North/Up |
| 56 | float32[3] | velocity_variance_m2ps2, East/North/Up |

Flags: bit0 xy_valid, bit1 z_valid, bit2 heading_valid, bit3 mag_heading_fresh,
bit4 armed, bit5 gps_fix, bit6 xy_fusion_enabled, bit7 state_snapshot_present.
Bits8–15 zero. Without a snapshot, all flags zero, ages UINT32_MAX, trust/variances
NaN. Nonfinite or negative variances also encode NaN.

Heading validity uses existing `imuIsHeadingValid()` (including GPS heading).
Mag freshness separately requires a finite recent magnetic yaw update, a successful
mag sample <=100ms old, trusted/calibrated compass, and no active mag calibration.
Base `compassEnabledAndCalibrated()` and attitude/control eligibility are unchanged.

source_flags are measurements incorporated **in this estimator update**: bit0 GPS
XY, bit1 GPS Z, bit2 barometer Z, bit3 rangefinder Z, bit4 optical-flow XY; other bits
zero. These do not declare sensor health/accuracy. gps_fix_type is 0 if no GPS sensor,
1 if no fix, 3 if base GPS_FIX is set. The base solution does not retain RTK/2D type;
no such precision classification is invented.

Ages track the original `lastXYMeasurementUs`/`lastZMeasurementUs` Kalman-update
events. Seen flags handle t=0; 64-bit bookkeeping avoids wrapping stale ages into
fresh ones. Never observed/saturated age is UINT32_MAX. Age is **at state_time_usec**;
receivers add elapsed time since that epoch. Existing fusion can reuse the latest
barometer/rangefinder/flow value every update: these are accepted-fusion-update ages,
**not independent physical-sensor freshness proof**. GPS uses gpsHasNewData().
Those algorithms are unchanged.

XY validity retains its original 2-second timeout and is false when fusion is
disabled (normally disarmed). ROS independently checks state/observation ages,
heading policy, flags, finite values, covariance and boot/reset session. Valid flags
and quality=0 alone do not establish high-rate control suitability. Variances are
actual P00/P11 times 0.0001 (cm²→m² and (cm/s)²→(m/s)²), not inferred from trust.

## Resets

The uint32 counter starts at zero in boot memory; estimator initialization increments
once. Explicit XY reset, explicit Z reset and disabled→enabled XY reinitialization
each increment once. Immediate GPS-origin capture inside an XY reset belongs to
that event, not a second count. A later first GPS-origin capture increments
separately. Arming can reset Z and reinitialize XY (two actual filter events).
Continuous barometer offset cross-calibration is not a discrete reset. Reset call
order/filter logic are unchanged. Reset invalidates the old snapshot immediately;
next completed update carries the new count. Counters use modular uint32 arithmetic.

## Capacity and diagnostics

MAVLink telemetry task: 1000Hz when configured. Estimator remains 100Hz. Deadlines
handle millis wrap, advance from previous deadlines to avoid accumulated jitter,
and skip missed slots without catch-up bursts. If a state is not yet available,
the due slot waits for the next 1ms poll rather than consuming a 10ms interval. Health is phased 5ms after ODOMETRY.

ODOMETRY <=233 payload+12 framing=245 bytes. Used health payload is <=73+12=85 bytes
on wire (266 bytes if all 249 extension payload bytes were used). Default bound:
`245*100 + 85*50 = 28750 bytes/s`, **287500 bit/s or 31.2% of 921600** at 8N1.
Full 266-byte health would yield 41.0%. These are theoretical capacity bounds.
These figures exclude origin metadata, standard RC/system/battery/heartbeat telemetry
and optional HIGHRES_IMU (up to 75 bytes/frame, 37500 bytes/s at 500 Hz),
as well as the restored GLOBAL_POSITION_INT,
which adds up to 40 bytes per frame (80 bytes/s at the factory 2 Hz default).
Signing is not enabled; its 13 bytes would make ODOMETRY exceed a 256-byte TX buffer.

UART default TX buffer: 256 bytes, or 1280 with USE_MSP_DISPLAYPORT. Before writing,
check room for the full encoded frame. No waiting for drain and no partial frame. Submission counters cannot confirm
physical delivery or detect a driver suppressing output due to TX pin monitoring.
Command/Mission responses can also drop when congested; retain protocol retries,
no unbounded queue. A 245-byte frame takes ~2.66ms at 921600, beyond enqueue latency.

`mavlinkGetTelemetryStats()` exposes sentFrames, droppedFrames, odometryFrames,
healthFrames, noNewState, staleStates, lastStateLatencyUs, maxStateLatencyUs for a
debugger. noNewState counts due-slot polls without a fresh sample. Latency is state epoch→successful enqueue, not host arrival. Use CLI
`tasks`/`status` plus counters for future hardware CPU and UART checks. SITL TCP TX
is drained every 1ms solely from the dyad event thread, avoiding cross-thread access.

## MSP override

Ported msp_override_timeout_ms with PG layout compatibility, CLI read/write, channel
coverage and timeout regression tests. Default remains **300ms**, preserving the
reference branch behavior. For the requested flight watchdog explicitly set and
read back `set msp_override_timeout_ms = 50` / `get msp_override_timeout_ms` on the
intended deployed config. Zero disables override; >1000 is rejected by freshness
checking. Tests verify fresh at 50ms, stale at 51ms, including millis wrap. No board
configuration was changed here.

## Reproduction

Default host clang could not find C++ standard headers. GCC works; isolate outputs
to avoid mixing clang/GCC coverage objects. The ordinary SITL build omits telemetry;
the explicit flags below are necessary.

```sh
make -C src/test CC=gcc CXX=g++ OBJECT_DIR=/tmp/bf-odometry-release-tests \
  test_mavlink_odometry_unittest test_position_estimator_unittest \
  test_mavlink_time_unittest test_flight_imu_unittest \
  test_rx_msp_override_unittest test_pg_unittest \
  test_telemetry_mavlink_mission_unittest -j4
CCACHE_DIR=/tmp/bf-odometry-ccache CCACHE_TEMPDIR=/tmp LC_ALL=C \
  make CONFIG=GEPRC_TAKER_H743 -j4
CCACHE_DIR=/tmp/bf-odometry-ccache CCACHE_TEMPDIR=/tmp LC_ALL=C \
  make TARGET=SITL EXTRA_FLAGS='-DUSE_TELEMETRY -DUSE_TELEMETRY_MAVLINK' -j4
python3 src/test/sitl/mavlink_odometry_harness.py obj/main/betaflight_SITL.elf
git diff --check
```

SITL requires pymavlink and permission for localhost TCP/UDP. It supplies simulated
sensor inputs to the real estimator. Codec tests use synthetic snapshots. These
checks do not verify physical UART throughput, CPU margin, sensor latency or flight
performance. ROS subscriber integration and real hardware validation remain separate.

## Per-file review

| File | Change / interface / selective port |
|---|---|
| `docs/development/mavlink_odometry_protocol.md` | Protocol, timing/validity boundaries, capacity, per-file review, validation and publication instructions. |
| `mk/source.mk` | Register shared clock and ODOMETRY/health codec sources. |
| `src/main/cli/cli.c` | Port telemetry baud acceptance through 921600. |
| `src/main/cli/settings.c` | Expose msp_override_timeout_ms and mavlink_imu_rate for CLI read/write. |
| `src/main/common/float_bits.h` | Add IEEE-754 finite check that survives -ffast-math/-Ofast; used only for telemetry validation/health. |
| `src/main/drivers/serial_tcp.c` | Port single-event-thread TCP TX drain for SITL. |
| `src/main/fc/tasks.c` | Port 1000Hz MAVLink telemetry scheduling; estimator frequency unchanged. |
| `src/main/flight/imu.c` | Port observational mag-update timestamp/finite flag and separate heading-health getter; attitude equations untouched. |
| `src/main/flight/imu.h` | Declare imuIsMagHeadingValid(). |
| `src/main/flight/position_estimator.c` | Capture completed posterior/attitude/gyro; record accepted observation times, source flags, covariances and reset events; KF calculations unchanged. |
| `src/main/flight/position_estimator.h` | Define fcStateSnapshot_t and read-only positionEstimatorGetSnapshot(). |
| `src/main/pg/rx.c` | Port timeout default 300ms without changing existing control defaults. |
| `src/main/pg/rx.h` | Append timeout configuration while preserving PG v4 byte layout. |
| `src/main/sensors/acceleration.c` | Capture IMU telemetry snapshot after successful processed acceleration update. |
| `src/main/sensors/gyro.c`, `gyro.h` | Expose filtered-gyro update sequence for IMU field freshness bits. |
| `src/main/rx/msp.c` | Port configurable freshness check, including explicit 50ms setting and zero/invalid handling. |
| `src/main/sensors/compass.c` | Track successful mag read time and add separate compassIsHeadingFresh(); retain original control predicate. |
| `src/main/sensors/compass.h` | Declare read-only compassIsHeadingFresh(). |
| `src/main/telemetry/mavlink.c` | Fused-state streams plus optional IMU and restored GPS/RC/system/battery/heartbeat; preserve command/Mission handling; shared v2 TX sequence, TIMESYNC epoch, whole-frame TX/drop/latency metrics and interval validation. |
| `src/main/telemetry/telemetry.c`, `telemetry.h` | Append IMU rate setting, default off, preserving telemetry PG v6 prefix. |
| `src/main/telemetry/mavlink.h` | Declare TX diagnostics and pending-sample send callback contract. |
| `src/main/telemetry/mavlink_mission.c` | Remove periodic MISSION_CURRENT; retain on-demand cursor, transfer retries and reached events. |
| `src/main/telemetry/mavlink_mission.h` | Expose mavMissionSendCurrent() for query response. |
| `src/main/telemetry/mavlink_odometry.c` | Normalize/transform fused state, pack MAVLink2 ODOMETRY and fixed little-endian health; wrap-safe deadline helper. |
| `src/main/telemetry/mavlink_odometry.h` | Define protocol/rate constants and pack/scheduling interfaces. |
| `src/main/telemetry/mavlink_time.c` | Port unsigned micros extension and add shared estimator/TIMESYNC clock. |
| `src/main/telemetry/mavlink_time.h` | Document and declare clock contracts. |
| `src/platform/SIMULATOR/sitl.c` | Port 1ms dyad tick/update timeout. |
| `src/test/Makefile` | Register new test sources and per-test flags; compile actual codec/transport with -Ofast; isolate uncalled hardware functions. |
| `src/test/sitl/mavlink_odometry_harness.py` | Add simulated-input end-to-end wire, frequency, source-rate, load, response and stream-restriction checks. |
| `src/test/unit/flight_imu_unittest.cc` | Port magnetic heading health tests and mock freshness without changing controller tests. |
| `src/test/unit/mavlink_odometry_unittest.cc` | Add v2 byte/CRC decode, frames, rates, quaternion, health layout/unknowns, actual scheduler/TX/clock and congestion tests. |
| `src/test/unit/mavlink_time_unittest.cc` | Port repeated micros-wrap test. |
| `src/test/unit/pg_unittest.cc` | Port RX PG legacy-layout/default/extension preservation regression. |
| `src/test/unit/position_estimator_unittest.cc` | Add actual fused-posterior-to-ODOMETRY consistency, reset, GPS outage/recovery, unknown-age and disarmed tests. |
| `src/test/unit/rx_msp_override_unittest.cc` | Port 50/51ms cutoff, wrap, short-frame and zero/invalid timeout tests. |
| `src/test/unit/telemetry_mavlink_mission_unittest.cc` | Retain Mission behavior tests, test on-demand cursor and prohibit periodic cursor; C++ compatibility for existing C static assert. |


## Git state and publication

Before: clean `mavlink-HZ-prompt`, HEAD c213bef857c8a5921c5c538c9c51995e66273411;
no pre-existing uncommitted changes. The target branch did not exist. No applicable
AGENTS.md was found in the checkout or ancestor directories. Created local
mavlink_odometry directly at base 6dbc4218fd6bc33bf16ea32c670304d4f89321d5;
no cherry-pick/commit was used. Reference branch still points to its original HEAD.
After: implementation files modified/untracked, no staged changes. No commit, push,
firmware flash, or real-aircraft connection. All files remain for review in the
original clean checkout; no worktree was needed.

After reviewing these exact files, publication commands (not executed):

```sh
git switch mavlink_odometry
git diff --check
git add -- \
  docs/development/mavlink_odometry_protocol.md \
  mk/source.mk \
  src/main/cli/cli.c \
  src/main/cli/settings.c \
  src/main/common/float_bits.h \
  src/main/drivers/serial_tcp.c \
  src/main/fc/tasks.c \
  src/main/flight/imu.c \
  src/main/flight/imu.h \
  src/main/flight/position_estimator.c \
  src/main/flight/position_estimator.h \
  src/main/pg/rx.c \
  src/main/pg/rx.h \
  src/main/rx/msp.c \
  src/main/sensors/compass.c \
  src/main/sensors/compass.h \
  src/main/telemetry/mavlink.c \
  src/main/telemetry/mavlink.h \
  src/main/telemetry/mavlink_mission.c \
  src/main/telemetry/mavlink_mission.h \
  src/main/telemetry/mavlink_odometry.c \
  src/main/telemetry/mavlink_odometry.h \
  src/main/telemetry/mavlink_time.c \
  src/main/telemetry/mavlink_time.h \
  src/platform/SIMULATOR/sitl.c \
  src/test/Makefile \
  src/test/sitl/mavlink_odometry_harness.py \
  src/test/unit/flight_imu_unittest.cc \
  src/test/unit/mavlink_odometry_unittest.cc \
  src/test/unit/mavlink_time_unittest.cc \
  src/test/unit/pg_unittest.cc \
  src/test/unit/position_estimator_unittest.cc \
  src/test/unit/rx_msp_override_unittest.cc \
  src/test/unit/telemetry_mavlink_mission_unittest.cc
git commit -m "Add fused-state MAVLink2 odometry and estimator health"
git push -u origin mavlink_odometry
```

## Final validation record (2026-10-26)

All commands in Reproduction were executed (GCC outputs in
`/tmp/bf-odometry-release-tests`). Results:

| Check | Result |
|---|---|
| mavlink_odometry_unittest | 11 passed; actual codec/transport C compiled with -Ofast |
| position_estimator_unittest | 8 passed, including actual posterior→ODOMETRY fields |
| mavlink_time_unittest | 1 passed, repeated wrap and duplicate clock ticks |
| flight_imu_unittest | 18 passed |
| rx_msp_override_unittest | 2 passed, including 50/51ms timeout and wrap |
| pg_unittest | 3 passed, legacy RX layout preserved |
| telemetry_mavlink_mission_unittest | 10 passed, no unsolicited periodic cursor |
| Total unit tests | **53 passed** |
| H743 GEPRC_TAKER_H743 firmware | Build passed, no compiler errors/warnings in final log |
| MAVLink-enabled SITL | Build and end-to-end harness passed |
| git diff --check | Passed |

Final SITL measurement uses **FC boot state time**, not host wall-clock rate:

- ODOMETRY **98.492Hz**; producer sequence rate **98.491Hz**; health **50.046Hz**.
- 494 ODOMETRY and 251 health messages in the sample window; 250 health epochs
  matched ODOMETRY in that window (window edges/task phase need not pair every frame).
- ODOMETRY state-time gaps: 10000–12263us. No duplicate/reversed state timestamps,
  malformed/CRC-failed frames, or extra periodic message types observed.
- Simulator-reported MSP scheduler load: 0%. This is not a useful H743 CPU estimate.
- Disable/restore, all tested legacy stream denials, capabilities, on-demand
  HEARTBEAT/MISSION_CURRENT, NaN/Inf interval denial and TIMESYNC passed.
- Source generation and output rates match within measurement resolution. A
  deterministic scheduler test emits exactly 100 new ODOMETRY samples per second;
  **this SITL run does not demonstrate exact sustained 100Hz** because the existing
  estimator task runs slightly below its nominal rate. No estimator/control timing
  or filter equations were altered to manufacture the target rate.

Earlier failures and resolutions: default clang lacked C++ headers; switching to
GCC required isolated objects to avoid mixed coverage runtimes. An initial localhost
startup attempt failed before a later launch succeeded. Integration found the old
Mission periodic cursor (removed in favor of on-demand queries), then exposed
`-ffast-math` folding finite checks (fixed using IEEE-754 exponent bits and tested
under -Ofast). No acceptance threshold was loosened to mask those failures.

Final artifacts (not flashed):

| Artifact | SHA-256 |
|---|---|
| obj/betaflight_2026.6.1_STM32H743_GEPRC_TAKER_H743.hex | 57dd20f971c729fc447be2288ef3512479d5f2dfa1f66b92e34ef457e3418573 |
| obj/main/betaflight_SITL.elf | cb7e314466c8941c2c60e455f947d42af3485380ad2c7a5f86ec65d6f0f98126 |

H743 link report: FLASH1 579411/1835008 bytes (31.58%), ITCM 18576/65536 (28.34%),
DTCM 17528/131072 (13.37%), RAM 103700/524288 (19.78%). Logs are retained in ignored
`obj/mavlink_odometry_validation/`: unit-tests.log, sitl.log, build-h743.log,
build-sitl.log. The production symbol `txStats.lto_priv.0` exists in both ELF files;
LTO can inline/remove the unused public getter, so inspect the symbol with a debugger.

Remaining boundaries: physical UART frames/baud/congestion and board CPU margin
are **not verified**; no hardware was connected. Tests establish v2 wire bytes in
the real software TX path and SITL TCP stream, not physical UART delivery. Enqueue
latency counters exist, but hardware latency distribution is unmeasured. Snapshot
state epochs are preserved; attitude/gyro are latest scheduler samples rather than
strictly synchronized measurements. True physical-sensor freshness, actual fusion
accuracy, ROS subscriber integration and flight behavior still require their own
validation. Default MSP timeout remains 300ms; a deployed 50ms watchdog requires
explicit configuration/readback as documented above.
