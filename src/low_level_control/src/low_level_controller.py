#!/usr/bin/env python3

import logging
import math
import argparse
import board
import busio
import adafruit_pca9685
from adafruit_servokit import ServoKit
import colorlog
import rclpy
from rclpy.node import Node
from rclpy.logging import LoggingSeverity
from geometry_msgs.msg import Twist


class LowLevelController(Node):

    # Input range constants
    SPEED_MIN = -1.0
    SPEED_MAX = 1.0
    STEERING_MIN = -math.pi / 2  # max left  (~-1.5708 rad)
    STEERING_MAX =  math.pi / 2  # max right (~+1.5708 rad)

    # ESC — connected to PCA9685 channel, controlled via raw duty cycle
    ESC_CHANNEL         = 8
    ESC_FREQUENCY_HZ    = 50    # Hz  — must match physical ESC calibration
    ESC_BACKWARD_MAX_US = 1500  # µs — full reverse
    ESC_IDLE_US         = 1600  # µs — neutral / armed
    ESC_FORWARD_MAX_US  = 1700  # µs — full forward

    # Servo — controlled via ServoKit (angle in degrees)
    SERVO_CHANNEL         = 4
    SERVO_ACTUATION_RANGE = 180  # degrees — full physical sweep of the servo
    SERVO_MIN_DEG         = 0    # degrees — full left
    SERVO_CENTER_DEG      = 50   # degrees — straight ahead
    SERVO_MAX_DEG         = 100  # degrees — full right
    SERVO_MIN_US          = 400  # µs — pulse width at 0°
    SERVO_MAX_US          = 2000 # µs — pulse width at 180°

    def __init__(self, verbose: bool = True):
        super().__init__('low_level_controller')
        # Suppress the duplicate rcutils console output for this node;
        # all logging goes through colorlog (self.logger) instead.
        self.get_logger().set_level(LoggingSeverity.FATAL)
        self._setup_logger(verbose)

        self.subscription = self.create_subscription(
            Twist,
            'vehicle_cmd',
            self._control_callback,
            10
        )

        self._init_i2c()

        self.logger.info('Low Level Controller started — subscribed to "vehicle_cmd"')
        self.logger.info(
            f'Speed range: [{self.SPEED_MIN}, {self.SPEED_MAX}]  |  '
            f'Steering range: [{self.STEERING_MIN:.4f}, {self.STEERING_MAX:.4f}] rad'
        )

    # ------------------------------------------------------------------
    # Logger setup
    # ------------------------------------------------------------------

    def _setup_logger(self, verbose: bool = True):
        """Configure a colorlog handler with human-readable timestamps.
        
        When verbose=False all handlers are removed so nothing prints to the terminal.
        """
        self.logger = logging.getLogger(self.get_name())
        self.logger.setLevel(logging.DEBUG)
        # Remove any handlers added by a previous run / re-init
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
                'DEBUG':    'cyan',
                'INFO':     'green',
                'WARNING':  'yellow',
                'ERROR':    'red',
                'CRITICAL': 'red,bg_white',
            },
        ))
        self.logger.addHandler(handler)

    # ------------------------------------------------------------------
    # I2C initialisation
    # ------------------------------------------------------------------

    def _init_i2c(self):
        """Open the I2C bus, configure PCA9685 for the ESC, and configure ServoKit for the servo."""
        self.logger.info(f'I2C bus — SCL: {board.SCL}  SDA: {board.SDA}')
        i2c = busio.I2C(board.SCL, board.SDA)

        # PCA9685: used for the ESC via raw duty-cycle writes
        self.pca = adafruit_pca9685.PCA9685(i2c)
        self.pca.frequency = self.ESC_FREQUENCY_HZ
    
        # ServoKit: handles PWM internals for the steering servo
        self.myKit = ServoKit(channels=16)
        self.myKit.servo[self.SERVO_CHANNEL].actuation_range = self.SERVO_ACTUATION_RANGE
        self.myKit.servo[self.SERVO_CHANNEL].set_pulse_width_range(
            self.SERVO_MIN_US, self.SERVO_MAX_US
        )

        # Centre servo and arm ESC at idle before any command arrives
        self.myKit.servo[self.SERVO_CHANNEL].angle = self.SERVO_CENTER_DEG
        self._set_esc_speed(0.0)
        self.logger.info('I2C initialised — ESC armed at idle, servo centred at 50°')

    # ------------------------------------------------------------------
    # ROS2 subscription callback
    # ------------------------------------------------------------------

    def _control_callback(self, msg: Twist):
        """
        Called every time a Twist message arrives on 'cmd_drive'.

        Message convention
        ------------------
        msg.linear.x  : speed          in [-1.0,  1.0]
                          -1.0 = max reverse
                           0.0 = standstill
                          +1.0 = max forward
        msg.angular.z : steering angle in [-pi/2, pi/2] radians
                          -pi/2 = max left
                           0.0  = straight ahead
                          +pi/2 = max right
        """
        speed          = self._clamp(msg.linear.x,  self.SPEED_MIN,    self.SPEED_MAX)
        steering_angle = self._clamp(msg.angular.z, self.STEERING_MIN, self.STEERING_MAX)

        self.logger.info(
            f'vehicle_cmd → speed: {speed:+.3f}  |  steering: {steering_angle:+.4f} rad'
        )

        self._set_esc_speed(speed)
        self._set_servo_angle(steering_angle)

    # ------------------------------------------------------------------
    # Hardware interface — ESC
    # ------------------------------------------------------------------

    def _set_esc_speed(self, speed: float):
        """
        Send a speed command to the ESC via PCA9685 over I2C.

        Parameters
        ----------
        speed : float
            Normalised speed in [-1.0, 1.0].
        """
        us = self._speed_to_pwm(speed)
        self.logger.debug(f'ESC speed: {speed:+.3f}  =>  {us} µs')
        # Convert µs to a 16-bit duty cycle value (0–65535)
        period_us = 1_000_000 / self.pca.frequency
        self.pca.channels[self.ESC_CHANNEL].duty_cycle = int(us / period_us * 65535)

    def _speed_to_pwm(self, speed: float) -> int:
        """
        Map normalised speed [-1, 1] to a PWM pulse width in microseconds.

          speed = -1.0  →  ESC_BACKWARD_MAX_US  (full reverse)
          speed =  0.0  →  ESC_IDLE_US          (neutral)
          speed = +1.0  →  ESC_FORWARD_MAX_US   (full forward)
        """
        if speed < 0.0:
            us = self.ESC_IDLE_US + speed * (self.ESC_IDLE_US - self.ESC_BACKWARD_MAX_US)
        else:
            us = self.ESC_IDLE_US + speed * (self.ESC_FORWARD_MAX_US - self.ESC_IDLE_US)
        return max(self.ESC_BACKWARD_MAX_US, min(self.ESC_FORWARD_MAX_US, int(us)))

    # ------------------------------------------------------------------
    # Hardware interface — Servo
    # ------------------------------------------------------------------

    def _set_servo_angle(self, angle: float):
        """
        Send a steering angle to the servo via I2C.

        Parameters
        ----------
        angle : float
            Steering angle in radians, in [-pi/2, pi/2].
        """
        degrees = self._angle_to_degrees(angle)
        self.logger.debug(f'Servo angle: {angle:+.4f} rad  =>  {degrees:.1f}°')
        self.myKit.servo[self.SERVO_CHANNEL].angle = degrees

    def _angle_to_degrees(self, angle: float) -> float:
        """
        Map steering angle [-pi/2, pi/2] to servo degrees [0, 100].

          -pi/2  →   0°  (full left)
           0     →  50°  (straight ahead)
          +pi/2  → 100°  (full right)
        """
        normalised = angle / (math.pi / 2)  # rescale to [-1, 1]
        degrees = self.SERVO_CENTER_DEG + normalised * self.SERVO_CENTER_DEG
        return max(float(self.SERVO_MIN_DEG), min(float(self.SERVO_MAX_DEG), degrees))

    # ------------------------------------------------------------------
    # Utilities
    # ------------------------------------------------------------------

    @staticmethod
    def _clamp(value: float, lo: float, hi: float) -> float:
        """Clamp *value* to the closed interval [lo, hi]."""
        return max(lo, min(hi, value))

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------

    def destroy_node(self):
        """Return hardware to a safe state and release I2C resources."""
        if hasattr(self, 'pca'):
            self._set_esc_speed(0.0)  # disarm ESC
            self.myKit.servo[self.SERVO_CHANNEL].angle = self.SERVO_CENTER_DEG  # centre servo
            self.pca.deinit()  # release PCA9685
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
