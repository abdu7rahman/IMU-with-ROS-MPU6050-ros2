# IMU with ROS 2 — MPU6050 (micro-ROS)

ROS 2 port of [IMU-with-ROS-MPU6050](https://github.com/abdu7rahman/IMU-with-ROS-MPU6050).
`rosserial` has no ROS 2 successor, so the board runs **micro-ROS** and talks
XRCE-DDS to a **micro-ROS agent** on the host.

## Wiring

Unchanged from the ROS 1 version.

| MPU6050 pin | Purpose |
|---|---|
| Vcc | +5V |
| GND | Ground |
| SCL | I2C clock |
| SDA | I2C data |
| INT | data-ready interrupt (optional, unused by this sketch) |

## Layout

```
arduino/imu_microros/   micro-ROS sketch (replaces the rosserial .ino)
imu_ros2/               ament_python package — host-side subscriber + launch
```

## Build the firmware

Install [micro_ros_arduino](https://github.com/micro-ROS/micro_ros_arduino) for
your ROS 2 distro, open `arduino/imu_microros/imu_microros.ino`, and flash.
Hold the board flat and still while it boots — the first two seconds average 200
samples to find the gyro and accelerometer zero offsets.

## Build the host package

```bash
mkdir -p ~/ros2_ws/src && cp -r imu_ros2 ~/ros2_ws/src/
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select imu_ros2
source install/setup.bash
sudo apt install ros-$ROS_DISTRO-micro-ros-agent
```

## Run

```bash
ros2 launch imu_ros2 imu.launch.py serial_port:=/dev/ttyUSB0
```

## Topics

| Topic | Type | Published by |
|---|---|---|
| `/imu/data` | `sensor_msgs/msg/Imu` | board |
| `/imu/rpy` | `geometry_msgs/msg/Vector3` | board — radians |
| `/imu/rpy_degrees` | `geometry_msgs/msg/Vector3` | monitor node |
| `/tf` | `base_link` → `imu_link` | monitor node, if `publish_tf` |

```bash
ros2 topic echo /imu/data
ros2 run rviz2 rviz2   # add an Imu display on /imu/data
```

## Supported boards — read this before flashing

**micro-ROS does not run on the ATmega2560 Mega (or any AVR board).** The
`micro_ros_arduino` library declares:

```
architectures = stm32, OpenCR, Teensyduino, samd, sam, mbed,
                esp32, mbed_portenta, mbed_giga, renesas_uno, mbed_opta
```

`avr` is absent, and it is not an oversight — micro-ROS needs far more RAM and
flash than an ATmega2560 has. `rosserial` ran on the Mega because it was a thin
serial protocol; micro-ROS embeds a whole XRCE-DDS client.

So this firmware needs a different board from the ROS 1 version.

### What to use instead

| Board | Pins | Notes |
|---|---|---|
| **Arduino Due** | 54 digital | Same form factor and pin numbering as the Mega, so the pin constants in these sketches transfer unchanged. **3.3 V logic** — see the warning below. |
| **Arduino Giga R1** | 76 digital | Most headroom; `mbed_giga`. 3.3 V logic. |
| **Teensy 4.1** | 42 digital | Fast and cheap, but pins above 41 have to be remapped. 3.3 V logic. |
| **ESP32** | ~34 GPIO | Wi-Fi transport instead of serial; needs the most remapping. 3.3 V logic. |

The Due is the least disruptive swap: it is pin-for-pin the same layout as the
Mega, so nothing in these sketches needs renumbering.

> **Voltage warning.** Every micro-ROS-capable board above is **3.3 V**, while the
> Mega is 5 V. Motor drivers, encoders and level-sensitive peripherals wired for
> 5 V logic need level shifters, and feeding 5 V into a 3.3 V pin will damage the
> board. Check each connection before powering up.

### If you must stay on the Mega

Keep ROS 1 on that board, or bridge it: run a small serial protocol of your own
between the Mega and a host-side ROS 2 node. That is more work than swapping the
board, which is why the board swap is the recommendation here.

## What changed from ROS 1

| ROS 1 | ROS 2 |
|---|---|
| `rosserial` + `serial_node.py` | micro-ROS + `micro_ros_agent` |
| `ros::NodeHandle nh` | `rclc_support_t` / `rcl_node_t` |
| `nh.advertise()` | `rclc_publisher_init_default()` |
| `nh.spinOnce()` | `rclc_executor_spin_some()` |
| free-running `loop()` | `rclc_timer_init_default()` at 50 Hz |
| `Serial.print` debug | `/imu/rpy` topic |

### Fixes carried into the port

The ROS 1 sketch had several issues that would produce wrong numbers downstream.
They are corrected here rather than reproduced:

- **Units did not match `sensor_msgs/Imu`.** The message is specified as rad/s
  for `angular_velocity` and m/s² for `linear_acceleration`; the sketch published
  deg/s and g. Anything trusting the contract — `robot_localization`,
  `imu_filter_madgwick`, rviz — was off by ~57x and ~9.8x. The port converts.
- **Degrees were fed to a radians function.** `createQuaternionFromRPY()` takes
  radians, but `roll`/`pitch`/`yaw` were in degrees, so `orientation` was
  meaningless. The port converts before building the quaternion.
- **The calibration result was discarded.** `calculate_IMU_error()` computed
  offsets and printed them, then `loop()` used hard-coded constants (`-0.58`,
  `+1.58`, `+0.56`, `-2`, `+0.79`) instead. The port uses the measured values.
- **Sign error on the accelerometer offsets.** The constants were added where the
  computed error should be subtracted. The port subtracts.
- **`Serial.begin(57600)` fought rosserial for the UART.** rosserial owned that
  port, so the `Serial.print` calls corrupted the protocol stream. The debug
  output is a topic now.
- **Raw I2C reads were not sign-extended.** `Wire.read() << 8 | Wire.read()` was
  assigned to a `float` without an `int16_t` cast, so negative readings wrapped
  to large positives. The port casts.
- **`chatter` published an always-empty `Float64`.** Dropped.
- **No timestamp or `frame_id`.** The port stamps with `rmw_uros_epoch_nanos()`
  after a session time sync and sets `frame_id` to `imu_link`, so TF and message
  filters work.

The complementary filter (0.96 gyro / 0.04 accelerometer) and the covariance
values are unchanged from the original. Yaw still comes from integrating the
gyro alone, so it drifts — an MPU6050 has no magnetometer to correct it.
