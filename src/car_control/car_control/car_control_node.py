#!/usr/bin/env python3

import argparse
import logging
import math

import board
import busio
from adafruit_servokit import ServoKit
import colorlog
import rclpy
from geometry_msgs.msg import Twist
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from std_msgs.msg import Float32, Int32


class LowLevelController(Node):
    DEFAULT_QOS_DEPTH = 10

    # Servo — controlled via ServoKit (angle in degrees)
    SERVO_CHANNEL         = 4
    SERVO_ACTUATION_RANGE = 180  # degrees — full physical sweep of the servo
    SERVO_MIN_DEG         = 0    # degrees — full left
    SERVO_CENTER_DEG      = 50   # degrees — straight ahead
    SERVO_MAX_DEG         = 100  # degrees — full right
    SERVO_MIN_US          = 400  # µs — pulse width at 0°
    SERVO_MAX_US          = 2000 # µs — pulse width at 180°

    STEERING_MIN = -math.pi / 2  # max left  (~-1.5708 rad)
    STEERING_MAX =  math.pi / 2  # max right (~+1.5708 rad)

    def __init__(self, verbose: bool = True):
        super().__init__('low_level_controller')

        # Suppress the duplicate rcutils console output for this node;
        # all logging goes through colorlog (self.logger) instead.
        self.get_logger().set_level(LoggingSeverity.FATAL)
        self._setup_logger(verbose)

        self.ref_speed_publisher = self.create_publisher(
            Float32,
            '/ref_speed',
            self.DEFAULT_QOS_DEPTH,
        )

        self.vehicle_cmd_subscription = self.create_subscription(
            Twist,
            '/vehicle_cmd',
            self._vehicle_cmd_callback,
            self.DEFAULT_QOS_DEPTH,
        )
        self.measured_speed_subscription = self.create_subscription(
            Float32,
            '/measured_speed',
            self._measured_speed_callback,
            self.DEFAULT_QOS_DEPTH,
        )
        self.encoder_count_subscription = self.create_subscription(
            Int32,
            '/encoder_count',
            self._encoder_count_callback,
            self.DEFAULT_QOS_DEPTH,
        )
        self.control_force_subscription = self.create_subscription(
            Float32,
            '/control_force',
            self._control_force_callback,
            self.DEFAULT_QOS_DEPTH,
        )

        self.latest_ref_speed_mps = 0.0
        self.latest_measured_speed_mps = None
        self.latest_encoder_count = None
        self.latest_control_force = None

        self._init_i2c()

        self.logger.info(
            'Low Level Controller started — publishing /ref_speed and '
            'listening to /vehicle_cmd, /measured_speed, /encoder_count, /control_force'
        )

    # ------------------------------------------------------------------
    # Logger setup
    # ------------------------------------------------------------------

    def _setup_logger(self, verbose: bool = True):
        """Configure a colorlog handler with human-readable timestamps."""
        self.logger = logging.getLogger(self.get_name())
        self.logger.setLevel(logging.DEBUG)
        self.logger.handlers.clear()

        if not verbose:
            self.logger.addHandler(logging.NullHandler())
            return

        handler = logging.StreamHandler()
        handler.setFormatter(colorlog.ColoredFormatter(
            fmt='%(log_color)s%(levelname)-8s%(reset)s '
                '%(blue)s[%(asctime)s]%(reset)s '
                '%(cyan)s[%(name)s]%(reset)s: %(message)s',
            datefmt='%Y-%m-%d %H:%M:%S',
            log_colors={
                'DEBUG': 'cyan',
                'INFO': 'green',
                'WARNING': 'yellow',
                'ERROR': 'red',
                'CRITICAL': 'red,bg_white',
            },
        ))
        self.logger.addHandler(handler)

    # ------------------------------------------------------------------
    # I2C initialisation
    # ------------------------------------------------------------------

    def _init_i2c(self):
        """Open the I2C bus and configure ServoKit for the servo."""
        self.logger.info(f'I2C bus — SCL: {board.SCL}  SDA: {board.SDA}')
        i2c = busio.I2C(board.SCL, board.SDA)

        # ServoKit: handles PWM internals for the steering servo
        self.myKit = ServoKit(channels=16)
        self.myKit.servo[self.SERVO_CHANNEL].actuation_range = self.SERVO_ACTUATION_RANGE
        self.myKit.servo[self.SERVO_CHANNEL].set_pulse_width_range(
            self.SERVO_MIN_US, self.SERVO_MAX_US
        )

        # Centre servo before any command arrives
        self.myKit.servo[self.SERVO_CHANNEL].angle = self.SERVO_CENTER_DEG
        self.logger.info('I2C initialised — servo centred at 50°')

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------

    def _vehicle_cmd_callback(self, msg: Twist):
        """Publish the commanded speed in m/s to /ref_speed and control steering via servo."""
        ref_speed_mps = float(msg.linear.x)
        steering_angle = msg.angular.z

        if not math.isfinite(ref_speed_mps):
            self.logger.warning('Ignoring non-finite ref_speed from /vehicle_cmd')
            return

        # Clamp steering angle to valid range
        steering_angle = max(self.STEERING_MIN, min(self.STEERING_MAX, steering_angle))

        self.latest_ref_speed_mps = ref_speed_mps
        self.ref_speed_publisher.publish(Float32(data=ref_speed_mps))
        self._set_servo_angle(steering_angle)
        self._log_state('vehicle_cmd')

    def _measured_speed_callback(self, msg: Float32):
        self.latest_measured_speed_mps = float(msg.data)
        self._log_state('measured_speed')

    def _encoder_count_callback(self, msg: Int32):
        self.latest_encoder_count = int(msg.data)
        self._log_state('encoder_count')

    def _control_force_callback(self, msg: Float32):
        self.latest_control_force = float(msg.data)
        self._log_state('control_force')

    # ------------------------------------------------------------------
    # Hardware interface — Servo
    # ------------------------------------------------------------------

    def _set_servo_angle(self, angle: float):
        """Send a steering angle to the servo via I2C.

        Parameters
        ----------
        angle : float
            Steering angle in radians, in [-pi/2, pi/2].
        """
        degrees = self._angle_to_degrees(angle)
        self.logger.debug(f'Servo angle: {angle:+.4f} rad  =>  {degrees:.1f}°')
        self.myKit.servo[self.SERVO_CHANNEL].angle = degrees

    def _angle_to_degrees(self, angle: float) -> float:
        """Map steering angle [-pi/2, pi/2] to servo degrees [0, 100].

          -pi/2  →   0°  (full left)
           0     →  50°  (straight ahead)
          +pi/2  → 100°  (full right)
        """
        normalised = angle / (math.pi / 2)  # rescale to [-1, 1]
        degrees = self.SERVO_CENTER_DEG + normalised * self.SERVO_CENTER_DEG
        return max(float(self.SERVO_MIN_DEG), min(float(self.SERVO_MAX_DEG), degrees))

    def _log_state(self, source: str):
        measured_speed = self._format_float(self.latest_measured_speed_mps, suffix=' m/s')
        encoder_count = self._format_int(self.latest_encoder_count)
        control_force = self._format_float(self.latest_control_force)
        ref_speed = self._format_float(self.latest_ref_speed_mps, suffix=' m/s')

        self.logger.info(
            f'{source}: measured_speed={measured_speed} | '
            f'encoder_count={encoder_count} | '
            f'control_force={control_force} | '
            f'ref_speed={ref_speed}'
        )

    # ------------------------------------------------------------------
    # Utilities
    # ------------------------------------------------------------------

    @staticmethod
    def _format_float(value, suffix: str = '') -> str:
        if value is None:
            return 'n/a'
        return f'{value:+.3f}{suffix}'

    @staticmethod
    def _format_int(value) -> str:
        if value is None:
            return 'n/a'
        return str(value)

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------

    def destroy_node(self):
        """Return hardware to a safe state and release I2C resources."""
        if hasattr(self, 'myKit'):
            self.myKit.servo[self.SERVO_CHANNEL].angle = self.SERVO_CENTER_DEG  # centre servo
        self.logger.info('Low Level Controller shutting down')
        super().destroy_node()


# ----------------------------------------------------------------------
# Entry point
# ----------------------------------------------------------------------

def main(args=None):
    parser = argparse.ArgumentParser(
        description='Low Level Controller ROS2 node for an autonomous car.\n'
                    'Subscribes to vehicle_cmd and drives the ESC and steering servo via I2C.',
        epilog=(
            'vehicle_cmd topic contract\n'
            '\n'
            '  Msg type  : geometry_msgs/Twist\n'
            '  \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\n'
            '  linear.x  : speed          [-1.0 ... +1.0]\n'
            '                -1.0 = max reverse\n'
            '                 0.0 = standstill\n'
            '                +1.0 = max forward\n'
            '  angular.z : steering angle [-pi/2 ... +pi/2] rad\n'
            '                -1.5708 = full left\n'
            '                 0.0    = straight ahead\n'
            '                +1.5708 = full right\n'
            '  \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\n'
            '  All other Twist fields are ignored.\n'
            '\n'
            '  Quick test:\n'
            '    ros2 topic pub /vehicle_cmd geometry_msgs/Twist \\\n'
            '      "{linear: {x: 0.5}, angular: {z: 0.785}}"'
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        '-q', '--quiet',
        action='store_true',
        help='Suppress all log output'
    )
    parsed, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args if ros_args else args)
    controller = LowLevelController(verbose=not parsed.quiet)
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
