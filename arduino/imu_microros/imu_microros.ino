// MPU6050 IMU publisher — micro-ROS port of the original rosserial sketch.
//
// Wiring is unchanged: Vcc -> +5V, GND -> GND, SCL/SDA to the board's I2C pins.
//
// Unit handling differs from the ROS 1 sketch on purpose. sensor_msgs/Imu is
// specified as rad/s for angular_velocity and m/s^2 for linear_acceleration,
// and the ROS 1 version published deg/s and g. Anything downstream that trusts
// the message contract (robot_localization, imu_filter_madgwick, rviz) was being
// fed values off by 57x and 9.8x respectively, so the port converts properly.
// See README.md for the full list.

#include <micro_ros_arduino.h>
#include <Wire.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/vector3.h>
#include <micro_ros_utilities/string_utilities.h>

#define MPU 0x68  // MPU6050 I2C address

#define DEG_TO_RAD_F 0.017453292519943295f
#define G_TO_MS2 9.80665f

// Complementary filter weight on the gyro-integrated angle.
#define ALPHA 0.96f

rcl_publisher_t imu_publisher;
rcl_publisher_t rpy_publisher;
sensor_msgs__msg__Imu imu_msg_;
geometry_msgs__msg__Vector3 rpy_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

float AccX, AccY, AccZ;
float GyroX, GyroY, GyroZ;
float accAngleX, accAngleY, gyroAngleX, gyroAngleY;
float roll, pitch, yaw;  // radians

// Populated by calculate_IMU_error() at boot instead of the hard-coded
// constants the ROS 1 sketch used inline.
float AccErrorX, AccErrorY, GyroErrorX, GyroErrorY, GyroErrorZ;

float elapsedTime, currentTime, previousTime;

#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { error_loop(); } }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = fn; (void)rc; }

void error_loop() {
  while (1) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(100);
  }
}

static void quaternionFromRPY(float r, float p, float y,
                              float *qw, float *qx, float *qy, float *qz) {
  float cy = cos(y * 0.5f), sy = sin(y * 0.5f);
  float cp = cos(p * 0.5f), sp = sin(p * 0.5f);
  float cr = cos(r * 0.5f), sr = sin(r * 0.5f);
  *qw = cr * cp * cy + sr * sp * sy;
  *qx = sr * cp * cy - cr * sp * sy;
  *qy = cr * sp * cy + sr * cp * sy;
  *qz = cr * cp * sy - sr * sp * cy;
}

static void readAccel() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 6, true);
  // +/-2g range -> divide raw by 16384 to get g (datasheet).
  AccX = (int16_t)(Wire.read() << 8 | Wire.read()) / 16384.0f;
  AccY = (int16_t)(Wire.read() << 8 | Wire.read()) / 16384.0f;
  AccZ = (int16_t)(Wire.read() << 8 | Wire.read()) / 16384.0f;
}

static void readGyro() {
  Wire.beginTransmission(MPU);
  Wire.write(0x43);  // GYRO_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 6, true);
  // +/-250 deg/s range -> divide raw by 131 to get deg/s (datasheet).
  GyroX = (int16_t)(Wire.read() << 8 | Wire.read()) / 131.0f;
  GyroY = (int16_t)(Wire.read() << 8 | Wire.read()) / 131.0f;
  GyroZ = (int16_t)(Wire.read() << 8 | Wire.read()) / 131.0f;
}

// Average 200 samples with the board held flat to find the zero offsets.
void calculate_IMU_error() {
  for (int c = 0; c < 200; c++) {
    readAccel();
    AccErrorX += atan(AccY / sqrt(AccX * AccX + AccZ * AccZ)) * 180.0f / PI;
    AccErrorY += atan(-AccX / sqrt(AccY * AccY + AccZ * AccZ)) * 180.0f / PI;
  }
  AccErrorX /= 200.0f;
  AccErrorY /= 200.0f;

  for (int c = 0; c < 200; c++) {
    readGyro();
    GyroErrorX += GyroX;
    GyroErrorY += GyroY;
    GyroErrorZ += GyroZ;
  }
  GyroErrorX /= 200.0f;
  GyroErrorY /= 200.0f;
  GyroErrorZ /= 200.0f;
}

void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void)last_call_time;
  if (timer == NULL) {
    return;
  }

  readAccel();

  // Accelerometer-derived roll/pitch, in degrees, offset-corrected.
  accAngleX = atan(AccY / sqrt(AccX * AccX + AccZ * AccZ)) * 180.0f / PI - AccErrorX;
  accAngleY = atan(-AccX / sqrt(AccY * AccY + AccZ * AccZ)) * 180.0f / PI - AccErrorY;

  previousTime = currentTime;
  currentTime = millis();
  elapsedTime = (currentTime - previousTime) / 1000.0f;

  readGyro();
  GyroX -= GyroErrorX;
  GyroY -= GyroErrorY;
  GyroZ -= GyroErrorZ;

  // deg/s * s = deg
  gyroAngleX += GyroX * elapsedTime;
  gyroAngleY += GyroY * elapsedTime;
  float yawDeg = (yaw / DEG_TO_RAD_F) + GyroZ * elapsedTime;

  // Complementary filter: trust the gyro short-term, the accelerometer long-term.
  float rollDeg = ALPHA * gyroAngleX + (1.0f - ALPHA) * accAngleX;
  float pitchDeg = ALPHA * gyroAngleY + (1.0f - ALPHA) * accAngleY;

  // The ROS 1 sketch fed degrees straight into the quaternion helper, which
  // expects radians. Convert first.
  roll = rollDeg * DEG_TO_RAD_F;
  pitch = pitchDeg * DEG_TO_RAD_F;
  yaw = yawDeg * DEG_TO_RAD_F;

  float qw, qx, qy, qz;
  quaternionFromRPY(roll, pitch, yaw, &qw, &qx, &qy, &qz);

  int64_t now = rmw_uros_epoch_nanos();
  imu_msg_.header.stamp.sec = (int32_t)(now / 1000000000LL);
  imu_msg_.header.stamp.nanosec = (uint32_t)(now % 1000000000LL);

  imu_msg_.orientation.w = qw;
  imu_msg_.orientation.x = qx;
  imu_msg_.orientation.y = qy;
  imu_msg_.orientation.z = qz;

  // rad/s, per the sensor_msgs/Imu contract.
  imu_msg_.angular_velocity.x = GyroX * DEG_TO_RAD_F;
  imu_msg_.angular_velocity.y = GyroY * DEG_TO_RAD_F;
  imu_msg_.angular_velocity.z = GyroZ * DEG_TO_RAD_F;

  // m/s^2, per the sensor_msgs/Imu contract.
  imu_msg_.linear_acceleration.x = AccX * G_TO_MS2;
  imu_msg_.linear_acceleration.y = AccY * G_TO_MS2;
  imu_msg_.linear_acceleration.z = AccZ * G_TO_MS2;

  RCSOFTCHECK(rcl_publish(&imu_publisher, &imu_msg_, NULL));

  // Replaces the Serial.print debug output, which could not coexist with
  // rosserial on the same UART anyway.
  rpy_msg.x = roll;
  rpy_msg.y = pitch;
  rpy_msg.z = yaw;
  RCSOFTCHECK(rcl_publish(&rpy_publisher, &rpy_msg, NULL));
}

void setup() {
  set_microros_transport();
  pinMode(LED_BUILTIN, OUTPUT);

  Wire.begin();
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x00);  // wake the device
  Wire.endTransmission(true);

  calculate_IMU_error();
  delay(2000);  // give the agent a moment to come up

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "imu_node", "", &support));

  RCCHECK(rclc_publisher_init_default(
      &imu_publisher, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));

  RCCHECK(rclc_publisher_init_default(
      &rpy_publisher, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "imu/rpy"));

  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(20),
                                  timer_callback));
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  imu_msg_.header.frame_id =
      micro_ros_string_utilities_set(imu_msg_.header.frame_id, "imu_link");

  // Diagonal covariances, same values the ROS 1 sketch used.
  imu_msg_.orientation_covariance[0] = 0.0025;
  imu_msg_.orientation_covariance[4] = 0.0025;
  imu_msg_.orientation_covariance[8] = 0.0025;
  imu_msg_.angular_velocity_covariance[0] = 0.02;
  imu_msg_.angular_velocity_covariance[4] = 0.02;
  imu_msg_.angular_velocity_covariance[8] = 0.02;
  imu_msg_.linear_acceleration_covariance[0] = 0.04;
  imu_msg_.linear_acceleration_covariance[4] = 0.04;
  imu_msg_.linear_acceleration_covariance[8] = 0.04;

  currentTime = millis();
  rmw_uros_sync_session(1000);
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
}
