# Copyright 2025 The bme680_env Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Launch test for BME680 environmental sensor node."""

import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
from launch_testing_ros import WaitForTopics
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import FluidPressure, RelativeHumidity, Temperature
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch BME680 node in fake_mode for testing."""
    node = launch_ros.actions.Node(
        package='bme680_env',
        executable='bme680_node.py',
        name='bme680_env_node',
        parameters=[{
            'fake_mode': True,
            'publish_rate': 50.0,
        }],
    )
    return launch.LaunchDescription([
        node,
        launch_testing.actions.ReadyToTest(),
    ]), {'sensor_node': node}


class TestBME680Topics(unittest.TestCase):
    """Verify that all four topics publish valid sensor data."""

    def test_all_topics_published(self):
        """All 4 topics should receive at least one message within timeout."""
        topic_list = [
            ('bme680/pressure', FluidPressure),
            ('bme680/temperature', Temperature),
            ('bme680/humidity', RelativeHumidity),
            ('bme680/gas_resistance', Float32),
        ]
        with WaitForTopics(topic_list, timeout=10.0) as wait:
            received = wait.topics_received()
            self.assertEqual(received, {
                'bme680/pressure', 'bme680/temperature',
                'bme680/humidity', 'bme680/gas_resistance',
            })

    def test_pressure_range(self):
        """Pressure should be near standard atmospheric pressure (~101325 Pa)."""
        topic_list = [('bme680/pressure', FluidPressure)]
        with WaitForTopics(
            topic_list, timeout=10.0, messages_received_buffer_length=5
        ) as wait:
            msgs = wait.received_messages('bme680/pressure')
            self.assertGreater(len(msgs), 0)
            for msg in msgs:
                self.assertGreater(msg.fluid_pressure, 90000.0)
                self.assertLess(msg.fluid_pressure, 110000.0)
                self.assertEqual(msg.header.frame_id, 'bme680_link')

    def test_temperature_range(self):
        """Temperature should be near 25 C (fake_mode default)."""
        topic_list = [('bme680/temperature', Temperature)]
        with WaitForTopics(
            topic_list, timeout=10.0, messages_received_buffer_length=5
        ) as wait:
            msgs = wait.received_messages('bme680/temperature')
            self.assertGreater(len(msgs), 0)
            for msg in msgs:
                self.assertGreater(msg.temperature, 15.0)
                self.assertLess(msg.temperature, 35.0)
                self.assertEqual(msg.header.frame_id, 'bme680_link')

    def test_humidity_range(self):
        """Humidity should be 0.0-1.0 (RelativeHumidity convention)."""
        topic_list = [('bme680/humidity', RelativeHumidity)]
        with WaitForTopics(
            topic_list, timeout=10.0, messages_received_buffer_length=5
        ) as wait:
            msgs = wait.received_messages('bme680/humidity')
            self.assertGreater(len(msgs), 0)
            for msg in msgs:
                self.assertGreaterEqual(msg.relative_humidity, 0.0)
                self.assertLessEqual(msg.relative_humidity, 1.0)
                self.assertEqual(msg.header.frame_id, 'bme680_link')

    def test_gas_resistance_positive(self):
        """Gas resistance should be a positive value (Ohms)."""
        topic_list = [('bme680/gas_resistance', Float32)]
        with WaitForTopics(
            topic_list, timeout=10.0, messages_received_buffer_length=5
        ) as wait:
            msgs = wait.received_messages('bme680/gas_resistance')
            self.assertGreater(len(msgs), 0)
            for msg in msgs:
                self.assertGreater(msg.data, 0.0)


class TestBME680Services(unittest.TestCase):
    """Verify calibrate and reset services."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_bme680_services')

    def tearDown(self):
        self.node.destroy_node()

    def test_calibrate_service(self):
        """Calibrate should return success=True with 'fake' in message."""
        client = self.node.create_client(Trigger, 'bme680/calibrate')
        self.assertTrue(
            client.wait_for_service(timeout_sec=10.0),
            'calibrate service not available')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.result().success)
        self.assertIn('fake', future.result().message.lower())
        self.node.destroy_client(client)

    def test_reset_service(self):
        """Reset should return success=True with 'reset complete' message."""
        client = self.node.create_client(Trigger, 'bme680/reset')
        self.assertTrue(
            client.wait_for_service(timeout_sec=10.0),
            'reset service not available')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.result().success)
        self.assertIn('reset complete', future.result().message.lower())
        self.node.destroy_client(client)


class TestBME680Parameters(unittest.TestCase):
    """Verify runtime parameter changes."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_bme680_params')

    def tearDown(self):
        self.node.destroy_node()

    def test_change_publish_rate(self):
        """Publish_rate should be changeable at runtime."""
        client = self.node.create_client(
            SetParameters, 'bme680_env_node/set_parameters')
        self.assertTrue(
            client.wait_for_service(timeout_sec=10.0),
            'set_parameters service not available')
        request = SetParameters.Request()
        request.parameters = [
            Parameter('publish_rate', value=5.0).to_parameter_msg(),
        ]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.result().results[0].successful)
        self.node.destroy_client(client)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Verify clean shutdown."""

    def test_exit_code(self, proc_info):
        """Node should exit cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
