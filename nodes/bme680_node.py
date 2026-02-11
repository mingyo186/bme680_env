#!/usr/bin/env python3
# Copyright 2025 The bme680_env Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""ROS2 node for BME680 environmental sensor (pressure, temp, humidity, gas)."""

import time

from bme680_env.bme680_driver import BME680Driver, FakeBME680Driver
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure, RelativeHumidity, Temperature
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class BME680EnvNode(Node):
    """ROS2 node that reads BME680 over I2C and publishes environmental data."""

    def __init__(self):
        """Initialize the BME680 environmental sensor node."""
        super().__init__('bme680_env_node')

        # ── Declare parameters ────────────────────────────────────
        self.declare_parameter('fake_mode', True)
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('device_address', 0x76)
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('frame_id', 'bme680_link')
        self.declare_parameter('pressure_oversampling', 5)
        self.declare_parameter('temperature_oversampling', 2)
        self.declare_parameter('humidity_oversampling', 1)
        self.declare_parameter('iir_filter', 4)
        self.declare_parameter('gas_heater_temp', 320)
        self.declare_parameter('gas_heater_duration', 150)
        self.declare_parameter('pressure_variance', 0.0)
        self.declare_parameter('temperature_variance', 0.0)
        self.declare_parameter('humidity_variance', 0.0)

        # ── Read parameters ───────────────────────────────────────
        self.fake_mode = self.get_parameter('fake_mode').value
        self.bus_num = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('device_address').value
        rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.press_os = self.get_parameter('pressure_oversampling').value
        self.temp_os = self.get_parameter('temperature_oversampling').value
        self.hum_os = self.get_parameter('humidity_oversampling').value
        self.iir_filter = self.get_parameter('iir_filter').value
        self.gas_heater_temp = self.get_parameter('gas_heater_temp').value
        self.gas_heater_dur = self.get_parameter('gas_heater_duration').value
        self.press_var = self.get_parameter('pressure_variance').value
        self.temp_var = self.get_parameter('temperature_variance').value
        self.hum_var = self.get_parameter('humidity_variance').value

        # ── Bias (set by calibration) ──────────────────────────────
        self.press_bias = 0.0
        self.temp_bias = 0.0
        self.hum_bias = 0.0

        # ── Initialise driver ─────────────────────────────────────
        self._init_driver()

        # ── Publishers + timer ────────────────────────────────────
        self.pub_press = self.create_publisher(
            FluidPressure, 'bme680/pressure', 10)
        self.pub_temp = self.create_publisher(
            Temperature, 'bme680/temperature', 10)
        self.pub_hum = self.create_publisher(
            RelativeHumidity, 'bme680/humidity', 10)
        self.pub_gas = self.create_publisher(
            Float32, 'bme680/gas_resistance', 10)
        self.timer = self.create_timer(1.0 / rate, self._timer_cb)
        self.get_logger().info(
            f'Publishing on "bme680/pressure", "bme680/temperature", '
            f'"bme680/humidity", "bme680/gas_resistance" @ {rate} Hz')

        # ── Services ──────────────────────────────────────────────
        self.create_service(Trigger, 'bme680/calibrate', self._calibrate_cb)
        self.create_service(Trigger, 'bme680/reset', self._reset_cb)
        self.get_logger().info(
            'Services: "bme680/calibrate", "bme680/reset"')

        # ── Parameter change callback ─────────────────────────────
        self.add_on_set_parameters_callback(self._on_param_change)

    # ── Driver init helper ───────────────────────────────────────
    def _init_driver(self):
        """Initialize the BME680 driver in fake or real mode."""
        if self.fake_mode:
            self.driver = FakeBME680Driver()
            self.get_logger().info(
                'FAKE MODE enabled — generating random environmental data')
        else:
            try:
                self.driver = BME680Driver(
                    self.bus_num, self.address,
                    self.press_os, self.temp_os, self.hum_os,
                    self.iir_filter,
                    self.gas_heater_temp, self.gas_heater_dur)
                cid = self.driver.chip_id()
                self.get_logger().info(
                    f'BME680 initialised  bus={self.bus_num}  '
                    f'addr=0x{self.address:02X}  CHIP_ID=0x{cid:02X}')
            except Exception as e:
                self.get_logger().fatal(f'Failed to open BME680: {e}')
                raise

    # ── Timer callback ───────────────────────────────────────────
    def _timer_cb(self):
        """Read sensor data and publish on all four topics."""
        try:
            pressure, temperature, humidity, gas_res = self.driver.read_all()
        except OSError as e:
            self.get_logger().warn(
                f'I2C read error: {e}', throttle_duration_sec=2.0)
            return

        # Apply bias correction
        pressure -= self.press_bias
        temperature -= self.temp_bias
        humidity -= self.hum_bias

        stamp = self.get_clock().now().to_msg()

        # ── FluidPressure (Pa) ────────────────────────────────────
        press_msg = FluidPressure()
        press_msg.header.stamp = stamp
        press_msg.header.frame_id = self.frame_id
        press_msg.fluid_pressure = pressure
        press_msg.variance = self.press_var
        self.pub_press.publish(press_msg)

        # ── Temperature (C) ──────────────────────────────────────
        temp_msg = Temperature()
        temp_msg.header.stamp = stamp
        temp_msg.header.frame_id = self.frame_id
        temp_msg.temperature = temperature
        temp_msg.variance = self.temp_var
        self.pub_temp.publish(temp_msg)

        # ── RelativeHumidity (%RH, 0.0-1.0) ─────────────────────
        hum_msg = RelativeHumidity()
        hum_msg.header.stamp = stamp
        hum_msg.header.frame_id = self.frame_id
        hum_msg.relative_humidity = humidity / 100.0
        hum_msg.variance = self.hum_var
        self.pub_hum.publish(hum_msg)

        # ── Gas Resistance (Ohms) ────────────────────────────────
        gas_msg = Float32()
        gas_msg.data = float(gas_res)
        self.pub_gas.publish(gas_msg)

    # ── Service: /bme680/calibrate ───────────────────────────────
    def _calibrate_cb(self, request, response):
        """Handle calibrate service: collect samples to compute bias."""
        if self.fake_mode:
            response.success = True
            response.message = 'Calibration complete (fake)'
            self.get_logger().info(
                'Calibration requested in fake mode — skipped')
            return response

        self.get_logger().info(
            'Calibrating — collecting data for 2 seconds...')
        press_samples = []
        temp_samples = []
        hum_samples = []
        end_time = time.monotonic() + 2.0
        while time.monotonic() < end_time:
            try:
                p, t, h, _ = self.driver.read_all()
                press_samples.append(p)
                temp_samples.append(t)
                hum_samples.append(h)
            except OSError:
                pass
            time.sleep(0.05)

        if not press_samples:
            response.success = False
            response.message = 'Calibration failed — no samples collected'
            return response

        n = len(press_samples)
        self.press_bias = sum(press_samples) / n - 101325.0
        self.temp_bias = 0.0
        self.hum_bias = 0.0

        response.success = True
        response.message = (
            f'Calibration complete — {n} samples, '
            f'pressure_bias={self.press_bias:.2f} Pa')
        self.get_logger().info(response.message)
        return response

    # ── Service: /bme680/reset ───────────────────────────────────
    def _reset_cb(self, request, response):
        """Handle reset service: clear bias and reinitialize sensor."""
        self.press_bias = 0.0
        self.temp_bias = 0.0
        self.hum_bias = 0.0
        self.driver.close()
        self._init_driver()

        response.success = True
        response.message = 'Sensor reset complete'
        self.get_logger().info(response.message)
        return response

    # ── Runtime parameter change ─────────────────────────────────
    def _on_param_change(self, params):
        """Handle runtime parameter changes such as publish_rate."""
        for param in params:
            if param.name == 'publish_rate':
                new_rate = param.value
                if new_rate <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate must be > 0')
                self.timer.cancel()
                self.timer = self.create_timer(
                    1.0 / new_rate, self._timer_cb)
                self.get_logger().info(
                    f'publish_rate changed to {new_rate} Hz')
        return SetParametersResult(successful=True)


def main(args=None):
    """Entry point for the BME680 environmental sensor node."""
    rclpy.init(args=args)
    node = BME680EnvNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.driver.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
