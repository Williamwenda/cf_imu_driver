# imu_driver (ROS 2)

Self-contained ROS 2 package that turns a Crazyflie into an IMU sensor: it reads
the accelerometer + gyroscope over USB using the `cflib` **appchannel** and
republishes them as standard [`sensor_msgs/Imu`](https://docs.ros.org/en/jazzy/p/sensor_msgs/interfaces/msg/Imu.html)
messages.

This is the IMU counterpart of the `tdoa_driver` package and uses the same
appchannel mechanism. The stock `crazyflie-firmware` does not stream IMU over the
appchannel, so it requires a **small edit to the main firmware**: the IMU packet
is emitted directly from the sensor task (see
[Firmware integration](#firmware-integration) below). The two sides agree on a
fixed 30-byte packet format.

## How it works

```
   Crazyflie                                    Host PC
 ┌────────────┐  appchannel (USB CRTP)       ┌────────────────────────┐
 │ sensor task│  30-byte IMU packet          │ imu_appchannel_driver  │
 │ (prio 4)   │ ───────────────────────────► │ decodes "<IBB6f",      │
 │ sends acc/ │  t_us, stamp, header, 6 floats│ maps CF clock->ROS,    │
 │ gyro +     │  (stamped with the IMU       │ converts units,        │
 │ interrupt  │   data-ready interrupt time) │ publishes sensor_msgs/ │
 │ timestamp  │                              │ Imu on /imu/data_raw   │
 └────────────┘                              └────────────────────────┘
```

### Packet format (must match on both sides)

| field           | type      | bytes | meaning                                       |
|-----------------|-----------|-------|-----------------------------------------------|
| `t_us`          | uint32    | 4     | CF hardware µs timestamp (wraps ~71.6 min)    |
| `stamp`         | uint8     | 1     | marker byte `0xA9` (169)                      |
| `header`        | uint8     | 1     | marker byte `0x0D` (13)                       |
| `acc_x/y/z`     | 3× float  | 12    | accelerometer, **Gs**                         |
| `gyro_x/y/z`    | 3× float  | 12    | gyroscope, **deg/s**                          |

Total **30 bytes == `APPCHANNEL_MTU`**. Struct format: `"<IBB6f"`.

The driver converts accel Gs → m/s² (×9.80665) and gyro deg/s → rad/s (×π/180)
before publishing. No orientation is provided, so `orientation_covariance[0]` is
set to `-1` per the `sensor_msgs/Imu` convention.

### Timestamping (accuracy)

Each sample is timestamped **on the Crazyflie**, inside the IMU data-ready
interrupt (`sensorData.interruptTimestamp`, a microsecond hardware clock), so
inter-sample timing is free of USB/host/Python jitter (which would otherwise add
several ms of nondeterministic error if the host stamped on arrival). Because the
packet is built in the sensor task (priority 4) rather than a low-priority app
task, there is also no scheduling lag between the sample and the timestamp. The
driver unwraps the 32-bit µs counter and maps it onto ROS time with a fixed
offset estimated from the first packet — i.e. the first message is anchored to
its host arrival time and every subsequent stamp advances by the exact CF-clock
delta. Slow CF-vs-host clock drift (ppm level) accumulates over long runs; set
`use_onboard_timestamp:=false` to fall back to host arrival time if you prefer.

The IMU values are the low-pass-filtered `acc`/`gyro` the estimator uses, read
straight from `sensorData` in the sensor task — the same place the flight
controller consumes them, so nothing is stolen from its pipeline.

## Firmware integration

The IMU stream is produced by a small edit to the **main firmware**, not a
separate app. In `crazyflie-firmware`, the file
`src/hal/src/sensors_bmi088_bmp3xx.c` is modified to build the 30-byte packet and
call `appchannelSendDataPacket()` at the end of each sensor-task cycle, just
before `xSemaphoreGive(dataReady)`, using `sensorData.interruptTimestamp` and the
freshly computed `sensorData.acc` / `sensorData.gyro`. The edit is guarded by
`#define IMU_APPCHANNEL_STREAM 1` (set to 0 to disable). The appchannel itself is
always compiled in (`app_channel.o`) and initialised by `platformserviceInit()`,
so the app layer (`CONFIG_APP_ENABLE`) does **not** need to be enabled.

### Build & flash

```bash
cd /home/wenda/repositories/crazyflie-firmware
git submodule update --init --recursive   # once, if not already done
make cf2_defconfig                          # generate .config (once)
make -j$(nproc)                             # build cf2.hex / cf2.bin
# put the Crazyflie in bootloader mode (hold power button ~3 s), then:
make cload                                  # flash via Crazyradio / USB
```

> This is an in-tree edit, so it is re-applied automatically every time you
> rebuild the firmware, but you must re-apply it (or rebase it) when you pull a
> new firmware version. To temporarily disable the stream without reverting,
> set `IMU_APPCHANNEL_STREAM` to 0 and rebuild.

### Adapting which fields are sent

The values come from `sensorData` in the sensor task. To stream other quantities,
edit the packet build in `sensors_bmi088_bmp3xx.c` (e.g. add `sensorData.mag.*`
in gauss, or `sensorData.baro`). Keep the total packet ≤ 30 bytes (the appchannel
MTU); it is currently exactly 30, so adding fields means dropping others. If you
change the layout, update `_PACKET_FMT` / markers in
[imu_driver/imu_appchannel_driver.py](imu_driver/imu_appchannel_driver.py) to match.

## Build & run the ROS 2 driver

### Dependencies

- ROS 2 (Jazzy), `rclpy`, `sensor_msgs`
- [`cflib`](https://github.com/bitcraze/crazyflie-lib-python): `pip install cflib`
- USB permissions for the Crazyflie radio/dongle (Bitcraze udev rules)

### Build

From your colcon workspace root (the directory whose `src/` contains this package):

```bash
colcon build --packages-select imu_driver
source install/setup.bash
```

### Run

```bash
ros2 launch imu_driver imu_driver.launch.py
# overrides:
ros2 launch imu_driver imu_driver.launch.py uri:=usb://0 topic:=/imu/data_raw

# or directly:
ros2 run imu_driver imu_appchannel_driver --ros-args -p uri:=usb://0

# inspect:
ros2 topic echo /imu/data_raw
ros2 topic hz /imu/data_raw      # should report up to ~1000 Hz (USB permitting)
```

## Parameters

| Parameter                          | Type   | Default          | Description                                         |
|------------------------------------|--------|------------------|-----------------------------------------------------|
| `uri`                              | string | `usb://0`        | cflib link URI of the Crazyflie                     |
| `topic`                            | string | `imu/data_raw`   | Topic for the published `sensor_msgs/Imu`           |
| `frame_id`                         | string | `crazyflie_imu`  | `frame_id` stamped into the message header          |
| `linear_acceleration_covariance`   | double | `0.0`            | Diagonal accel covariance (0 = unknown but present) |
| `angular_velocity_covariance`      | double | `0.0`            | Diagonal gyro covariance  (0 = unknown but present) |
| `use_onboard_timestamp`            | bool   | `true`           | `true`: stamp from the CF µs clock; `false`: host arrival time |

> The streaming rate is not a ROS parameter: the firmware sends one packet per
> sensor-task cycle (~1 kHz, the gyro ODR). To throttle it, send only every Nth
> cycle in `sensors_bmi088_bmp3xx.c`.

## Layout

```
imu_driver/
├── package.xml
├── setup.py / setup.cfg
├── resource/imu_driver
├── imu_driver/
│   ├── __init__.py
│   └── imu_appchannel_driver.py      # the rclpy driver node
└── launch/
    └── imu_driver.launch.py
```

The firmware side lives in your `crazyflie-firmware` checkout, as an edit to
`src/hal/src/sensors_bmi088_bmp3xx.c` (see [Firmware integration](#firmware-integration)).
