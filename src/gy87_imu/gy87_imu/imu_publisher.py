#!/usr/bin/env python3

# ===== GY-87 IMU Publisher Node =====

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, FluidPressure, Temperature
from std_msgs.msg import Header
import smbus2
import time
import math


# ===== MPU6050 Register Map =====
MPU6050_ADDR = 0x68
PWR_MGMT_1 = 0x6B
ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H = 0x43
ACCEL_SCALE = 16384.0  # ±2g range  → LSB/g
GYRO_SCALE = 131.0  # ±250°/s    → LSB/(°/s)

# ===== BMP180 Register Map =====
BMP180_ADDR = 0x77
BMP180_CAL_AC1 = 0xAA
BMP180_CTRL = 0xF4
BMP180_DATA = 0xF6

# ===== HMC5883L Register Map =====
HMC_ADDR = 0x1E
HMC_CONFIG_A = 0x00
HMC_DATA_X_H = 0x03


class GY87Publisher(Node):

    def __init__(self):
        super().__init__("gy87_publisher")
        self.bus = smbus2.SMBus(1)

        # ===== Publishers =====
        self.imu_pub = self.create_publisher(Imu, "/imu/raw", 10)
        self.mag_pub = self.create_publisher(MagneticField, "/imu/mag", 10)
        self.pres_pub = self.create_publisher(FluidPressure, "/imu/pressure", 10)
        self.temp_pub = self.create_publisher(Temperature, "/imu/temperature", 10)

        # ===== Init Sensors =====
        self._init_mpu6050()
        self._init_hmc5883l()

        self.timer = self.create_timer(0.02, self.publish_all)  # 50 Hz
        self.get_logger().info("GY-87 publisher started")

    def _init_mpu6050(self):
        # Wake up — register 0x6B = 0 clears sleep bit
        self.bus.write_byte_data(MPU6050_ADDR, PWR_MGMT_1, 0x00)
        time.sleep(0.1)
        # Disable I2C master mode so aux bus is pass-through
        self.bus.write_byte_data(MPU6050_ADDR, 0x6A, 0x00)  # USER_CTRL
        # Enable bypass mode — exposes HMC5883L directly on bus 1
        self.bus.write_byte_data(MPU6050_ADDR, 0x37, 0x02)  # INT_PIN_CFG
        time.sleep(0.05)

    def _init_hmc5883l(self):
        # 8 samples averaged, 15 Hz, normal measurement
        self.bus.write_byte_data(HMC_ADDR, HMC_CONFIG_A, 0x70)
        # Continuous measurement mode
        self.bus.write_byte_data(HMC_ADDR, 0x02, 0x00)
        time.sleep(0.05)

    def _read_word_2c(self, addr, reg):
        high = self.bus.read_byte_data(addr, reg)
        low = self.bus.read_byte_data(addr, reg + 1)
        val = (high << 8) + low
        return val - 65536 if val >= 0x8000 else val

    def publish_all(self):
        now = self.get_clock().now().to_msg()
        header = Header()
        header.stamp = now
        header.frame_id = "imu_link"

        # ===== Read MPU6050 =====
        ax = self._read_word_2c(MPU6050_ADDR, ACCEL_XOUT_H) / ACCEL_SCALE * 9.81
        ay = self._read_word_2c(MPU6050_ADDR, ACCEL_XOUT_H + 2) / ACCEL_SCALE * 9.81
        az = self._read_word_2c(MPU6050_ADDR, ACCEL_XOUT_H + 4) / ACCEL_SCALE * 9.81
        gx = (
            self._read_word_2c(MPU6050_ADDR, GYRO_XOUT_H) / GYRO_SCALE * math.pi / 180.0
        )
        gy = (
            self._read_word_2c(MPU6050_ADDR, GYRO_XOUT_H + 2)
            / GYRO_SCALE
            * math.pi
            / 180.0
        )
        gz = (
            self._read_word_2c(MPU6050_ADDR, GYRO_XOUT_H + 4)
            / GYRO_SCALE
            * math.pi
            / 180.0
        )

        imu_msg = Imu()
        imu_msg.header = header
        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az
        imu_msg.angular_velocity.x = gx
        imu_msg.angular_velocity.y = gy
        imu_msg.angular_velocity.z = gz
        imu_msg.orientation_covariance[0] = -1.0  # no orientation in raw msg

        # Realistic noise values for MPU6050
        imu_msg.angular_velocity_covariance[0] = 1.0e-4
        imu_msg.angular_velocity_covariance[4] = 1.0e-4
        imu_msg.angular_velocity_covariance[8] = 1.0e-4
        imu_msg.linear_acceleration_covariance[0] = 1.0e-2
        imu_msg.linear_acceleration_covariance[4] = 1.0e-2
        imu_msg.linear_acceleration_covariance[8] = 1.0e-2
        # No orientation from raw data — set covariance[0] = -1 to signal unknown
        imu_msg.orientation_covariance[0] = -1.0

        self.imu_pub.publish(imu_msg)

        # ===== Read HMC5883L =====
        mx = self._read_word_2c(HMC_ADDR, HMC_DATA_X_H) * 1e-4  # Gauss → Tesla approx
        mz = self._read_word_2c(HMC_ADDR, HMC_DATA_X_H + 2) * 1e-4
        my = self._read_word_2c(HMC_ADDR, HMC_DATA_X_H + 4) * 1e-4

        mag_msg = MagneticField()
        mag_msg.header = header
        mag_msg.magnetic_field.x = mx
        mag_msg.magnetic_field.y = my
        mag_msg.magnetic_field.z = mz
        self.mag_pub.publish(mag_msg)


def main(args=None):
    rclpy.init(args=args)
    node = GY87Publisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
