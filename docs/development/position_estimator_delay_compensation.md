# Betaflight 位置估计延迟补偿

## 时间轴与输出

原估计器在 100 Hz ALTITUDE 任务里以固定 10 ms 步长预测三个独立的 ENU 位置/速度 KF。它通过 `gpsHasNewData()` 从共享的 `gpsSol` 读取最新观测，并以当前更新时刻融合。气压、测距和光流也由该任务读取最新缓存，缓存值可能多次进入滤波器。

现在 ATTITUDE 任务在完成姿态更新后采集导航 IMU 样本。样本保存机体系比力（g）、姿态四元数、角速度（deg/s）、去重力后的 ENU 加速度（cm/s²）、本地时间和实际积分区间。生产者要求有新的成功加速度计读数。机体系到 ENU 的转换发生在采集时，历史传播直接用对应区间的 ENU 加速度。导航时间为 AHRS 捕获时刻，硬件采样、数字滤波和任务之间的相位差仍存在。

| 时间 | 含义 |
| --- | --- |
| `receivedTimeUs` | 生成完整有效观测时的飞控单调时钟 |
| `sampleTimeUs` | GPS 为 `max(0, receivedTimeUs − delayUs)`，其他传感器为本地生成时刻 |
| `fusedTimeUs` | 观测被校正到的历史 KF 时刻 |
| `fusionExecutionUs` | CPU 完成该 GPS 校正时的飞控时刻 |
| `fusionTimeUs` | 主 KF 已推进到的时刻 |
| `outputTimeUs` | 预测状态和 `snapshot.timeUs` 对应的最新导航 IMU 时刻 |

STM32 与 MAVLink TIMESYNC 共用扩展至 64 位的微秒时钟。SITL 使用主机单调运行时间，与仿真物理时钟独立。UBX 和 MSP2 保留接收机周内毫秒数，可用于同类消息去重和识别乱序。周内时间与飞控微秒时钟独立。第一版通过固定延迟估计采样时刻。

## 观测生产与消费

| 来源 | 生成时机与观测内容 |
| --- | --- |
| UBX NAV-PVT | 完整包通过校验且定位有效。位置和三轴速度各入队一次，可有不同补偿量 |
| UBX NAV-POSLLH / NAV-VELNED | 分别使用各自校验完成时刻和 iTOW。两类消息异步入队 |
| NMEA / AGRICA | 校验通过的 GGA 生成位置。带有效速度解的 AGRICA 单独生成速度。RMC 的地速和航向继续供现有 GPS 用户读取 |
| MSP | MSP2_SENSOR_GPS 用完整的 NED 速度和位置。MSP_SET_RAW_GPS 只生成位置观测 |
| Virtual GPS | GPS 任务以原有 10 Hz 读取并发布一份完整的新快照，以该任务读取时刻为本地近似。跨线程复制期间由互斥锁保护，重复馈送序号不会再次融合 |
| DroneCAN | 接收并解码有效 Fix2 时拷贝位置和三轴速度，与旧的 GPS 任务缓存发布并行 |
| Barometer | 一次有效压力转换生成一个高度观测，读数失效时保留原驱动显示值 |
| Rangefinder | 每个有效的新测距结果经原有倾斜校正后入队 |
| Optical flow | 新光流经现有延时陀螺去旋转及滤波后，用观测生成时可用的 AHRS 姿态和最近的有效测距高度换算水平速度，再入队 |

固定容量的 128 条观测队列按采样时刻稳定排序。位置与速度使用自己的方差和采样时刻，DOP 回退、噪声常量、气压偏好和光流质量规则沿用原实现。气压漂移校准用该气压观测历元上的 KF 高度，以及此前 500 ms 内在历史 KF 上融合的 GPS 或测距锚点。光流和测距时刻是处理时刻的近似，测距高度在两次有效测量之间保持。

接收时已经早于主 KF 的观测被计数并丢弃。等候观测一直留在队列，直至 KF 可达其时刻。队列满时保留原有条目并丢弃新条目。GPS 乱序或重复 iTOW 计入丢弃计数，接收中断满 2 秒后可用新 iTOW 重新开始。

## 三轴滤波和前向传播

当最新 IMU 时刻为 `t`、配置时域为 `D` 时，KF 目标时刻为 `t − D`。启动时以首个有效 IMU 时刻作为回放最早边界。启动观测早于该边界时丢弃，并等待新的观测。控制输出的有效性来自已经实际融合的观测和可用的 IMU 历史。

主 KF 按时间顺序推进到每个可融合的观测时刻。落在 IMU 区间内部的观测会把该区间拆分，在校正前后使用该区间自己的加速度。每轴状态 `x = [p, v]ᵀ`。区间时长为 `h` 时，`p' = p + vh + ah²/2`，`v' = v + ah`。协方差沿用 `P' = F P Fᵀ + B Q_accel Bᵀ`，其中 `F = [[1,h],[0,1]]`，`B = [h²/2,h]ᵀ`。拆分后 `kalmanPredict()` 用实际子区间步长，离散过程噪声也按子区间计算，因此拆分后的协方差与整步计算有所区别。

输出预测从三个历史后验的副本开始，推进到最新导航 IMU 时刻，同时传播协方差。其循环只做预测。位置保持、高度保持和 MAVLink ODOMETRY 使用同一当前状态和相应的方差。快照的观测年龄从实际成功融合的观测采样时刻算起。FC 的 XY/Z 有效性仍采用 2 s 观测超时。MAVLink 状态传输仍有独立的 20 ms 输出状态年龄门槛。

XY/Z 各有复位时间和观测代数，一个轴组复位不会清除另一轴组的估计。GPS 晚获定位时在该历史观测处建立水平原点并保留 ENU 速度。GPS 投影比例变化会使旧水平观测失效。IMU 间隔超过 50 ms 或环覆盖掉主 KF 尚未处理的历史时，输出无效并重建时间轴，保持局部位置和坐标原点，重新建立速度、方差及观测有效性。位置控制的原有传感器与姿态门槛继续生效。

PX4 v1.16.0 的 `setIMUData()` 对 IMU 降采样并维护延迟时域，`setGpsData()` 将延迟补偿后的 GPS 放入观测缓冲。 `Ekf::update()` 在最老 IMU 历元预测，GPS 控制取出已经到期的观测。PX4 输出预测器用 IMU 增量更新当前状态，再用历史 EKF 后验做输出修正。Betaflight 借用双时间轴和观测缓冲的结构，直接回放三个二状态 KF 的副本。 [EstimatorInterface](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/ekf2/EKF/estimator_interface.cpp) · [EKF update/predict](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/ekf2/EKF/ekf.cpp) · [GNSS fusion](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/ekf2/EKF/aid_sources/gnss/gps_control.cpp) · [Output predictor](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/ekf2/EKF/output_predictor/output_predictor.cpp)

## CLI 与日志

```text
set gps_pos_delay_ms = 200
set gps_vel_delay_ms = 300
set estimator_delay_max_ms = 400
save
```

每项范围 0–500 ms，出厂值均为 0。融合时域必须覆盖两项 GPS 延迟，示例提供 100 ms 余量，数值用于测试。错误组合让估计器状态失效，CLI `status` 与 `POSITION_TIMING` 可定位原因。设置改变会重建时间轴。零时域依旧在下一导航 tick 按原有 predict/update 顺序处理观测，传播步长来自实际 IMU。PG_POSITION 保持 v7，新字段附加在旧记录之后。短记录由 Betaflight 的同版本加载逻辑保留旧字段、补零新增默认值，CLI `get`、`diff`、`dump` 和配置回读继续走原有 PG 路径。

| `debug_mode` | Blackbox debug 0–7 |
| --- | --- |
| `POSITION_TIMING` | 时域 ms、IMU 条数、待融合观测条数、迟到或乱序丢弃、观测溢出、IMU 时间错误、IMU 历史溢出、配置有效 |
| `POSITION_GPS_TIMING` | 最近成功融合的位置 sample/received/KF epoch，速度 sample/received/KF epoch，位置和速度实际校正 CPU 时刻 |
| `POSITION_PREDICTION` | 东轴历史位置/速度、预测位置/速度、GPS 东轴位置/速度创新、前向传播用时、估计器更新总用时 |

计数器日志取低 16 位。GPS 时间取毫秒的低 16 位，用模 65536 的差值解读各阶段。预测位置/速度和创新使用 dm、dm/s，用时使用 µs。启用 `POSITION_GPS_TIMING` 时，用 receive 减 sample 验证各自配置的延迟，用 KF epoch 减 sample 验证历史对齐。启用 `POSITION_TIMING` 检查时域、覆盖和丢弃，`POSITION_PREDICTION` 对照历史与当前状态。配合 ODOMETRY `time_usec`、健康包观测年龄以及独立真值检查输出是否推进到了正确时刻。三种模式复用现有调试通道。

## 可重复验证

```sh
make -C src/test CC=gcc CXX=g++ OBJECT_DIR=/tmp/bf-delay-tests -j8 \
  test_position_estimator_unittest test_flight_imu_unittest test_position_nav_unittest \
  test_gps_nmea_unittest test_dronecan_gnss_unittest test_mavlink_time_unittest \
  test_mavlink_odometry_unittest test_pg_unittest
mkdir -p /tmp/bf-delay-build/h7/bin /tmp/bf-delay-build/sitl/bin
make CONFIG=IFLIGHT_BLITZ_H7_PRO OBJECT_DIR=/tmp/bf-delay-build/h7/obj \
  BIN_DIR=/tmp/bf-delay-build/h7/bin -j8
make TARGET=SITL EXTRA_FLAGS='-DUSE_TELEMETRY -DUSE_TELEMETRY_MAVLINK' \
  OBJECT_DIR=/tmp/bf-delay-build/sitl/obj BIN_DIR=/tmp/bf-delay-build/sitl/bin -j8
python3 src/test/sitl/mavlink_odometry_harness.py /tmp/bf-delay-build/sitl/obj/betaflight_SITL.elf
python3 src/test/sitl/mavlink_odometry_harness.py /tmp/bf-delay-build/sitl/obj/betaflight_SITL.elf --delay-compensation
```

单元测试覆盖零时域与原 KF 一致性、300 ms 的匀速/匀加速、150/300 ms 的独立 GPS 延迟、8/12/9/11 ms 的非均匀采样、动态姿态、异步观测、无 GPS、时钟回绕、溢出、GPS/IMU 中断及 XY/Z 复位。匀速用例以 10 m/s 行进，未补偿稳态约落后 3 m。匀加速用例以 10 m/s² 行进，补偿后速度误差容差为 0.08 m/s，位置误差容差为 0.1 m。SITL 延迟场景模拟 3 m/s 的虚拟 GPS 爬升，位置和速度分别滞后 150 ms 和 300 ms，检查当前状态时戳、MAVLink 速度/位置与观测年龄。


本次 Clang 14 全量测试通过 69 个目标、687 个用例。GCC 11 的 9 个专项测试目标通过 149 个用例。完整 GCC 11 运行中 8 个目标在干净的 `ecbc78db0` 基线也无法编译，涉及 C++ 中的 `_Static_assert` 和 C 中显式底层类型的枚举，这些目标由 Clang 全量运行覆盖。当前环境的 Clang 需要显式指向已安装的 GCC 11 C++ 头文件和库。

```sh
LIBRARY_PATH=/usr/lib/gcc/x86_64-linux-gnu/11 \
  make -C src/test CC=clang \
  CXX='clang++ -isystem /usr/include/c++/11 -isystem /usr/include/x86_64-linux-gnu/c++/11' \
  OBJECT_DIR=/tmp/bf-delay-clang-tests test -j8
```

IFLIGHT_BLITZ_H7_PRO HEX 和 MAVLink SITL ELF 均构建成功。零延迟的标准 SITL 用例通过，ODOMETRY 为 99.113 Hz，健康包为 50.365 Hz。延迟场景的高度残差中位数为 −0.040 m、垂直速度中位数为 3.000 m/s，健康包报告的 Z 观测年龄为 400.1–467.4 ms。通过单文件构建核对了 GPS-only、Baro-only、光流有/无测距和所有观测传感器关闭的编译组合。

## 资源和验证边界

100 Hz 下，64 条 IMU 历史约覆盖 630 ms，500 ms 时域约回放 50 段正常区间。IFLIGHT_BLITZ_H7_PRO 的 IMU 历史为 4,616 B，128 条观测环为 6,144 B。与干净的 `ecbc78db0` H7 构建相比，链接结果的 `.bss` 增加 10,972 B，`text` 增加 5,292 B，`data` 减少 8 B。单次更新遍历所需 IMU 区间和到期观测，按时间插入观测最坏移动 127 条队列项。容量用尽时有显式诊断。程序使用静态队列和栈上的 KF 副本。

台架需用实际接收机、UART/CAN 配置和独立运动参考测量各观测的有效延迟与波动。实机仍需检查 400/500 ms 时域下的 Blackbox 更新耗时、最坏 PID 周期、丢弃计数和预测漂移。固定延迟对接收链路抖动和厂商内部滤波变化敏感。后续可用硬件同步改善采样时间，当前验证范围为单元测试、SITL 和编译。

## 文件改动

| 文件 | 用途 |
| --- | --- |
| `src/main/flight/position_estimator.c` | 时间有序的观测队列、分段延迟融合、前向预测、轴向复位及诊断 |
| `src/main/flight/position_estimator.h` | 传感器生产入口和诊断数据接口 |
| `src/main/flight/position_history.h`（新增） | 静态 IMU 环形缓冲及按时间顺序读写 |
| `src/main/flight/imu.c` | 在姿态任务内捕获同一导航历元的 IMU 输入 |
| `src/main/sensors/acceleration.c` / `.h` | 写入和声明最后一个成功的加速度计采样时刻 |
| `src/main/sensors/barometer.c` | 有效压力转换生成一次高度观测 |
| `src/main/sensors/rangefinder.c` | 新测距结果完成倾斜补偿后提交观测 |
| `src/main/sensors/opticalflow.c` | 新光流完成去旋转和滤波后提交观测 |
| `src/main/io/gps.c` | 在 UBX、NMEA、AGRICA 解码及 Virtual GPS 发布时提交独立观测 |
| `src/main/io/gps_virtual.c` / `.h` | 跨线程一致地返回 GPS 数据和馈送序号 |
| `src/main/io/dronecan/dronecan_gnss.c` | 在有效 Fix2 生成时提交位置和速度 |
| `src/main/msp/msp.c` | 校验 GPS 载荷长度并提交观测，解码 MSP2 的三轴速度 |
| `src/main/flight/position.h` / `.c` | 追加延迟配置及一致性检查，设置零延迟默认值 |
| `src/main/cli/settings.c` / `cli.c` | 注册三个参数，并在 `status` 显示无效配置 |
| `src/main/build/debug.h` / `debug.c` | 追加三个可选 Blackbox 调试模式 |
| `src/test/Makefile` | 链接 PG 兼容性测试所需模块并启用光流测试组合 |
| `src/test/unit/position_estimator_unittest.cc` | 延迟融合、当前状态、异常和复位回归 |
| `src/test/unit/flight_imu_unittest.cc` | 姿态生产入口测试替身、旧 PG 记录兼容测试及 Clang 夹具初始化修正 |
| `src/test/unit/gps_nmea_unittest.cpp` | 核对各协议的生产时机、独立观测和短 UBX 载荷 |
| `src/test/unit/cli_unittest.cc` / `dronecan_gnss_unittest.cc` | 接入生产依赖的测试替身，保留原测试路径 |
| `src/test/sitl/mavlink_odometry_harness.py` | 增加虚拟 GPS 延迟爬升场景 |
| `docs/development/mavlink_odometry_protocol.md` | 更新现有线协议的时刻和观测年龄说明 |
