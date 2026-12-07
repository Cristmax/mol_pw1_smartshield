import math
import json
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool

from smartshield_sim.world_config import ROBOT_RADIUS

from smartshield_sim.safety_model import (
    MAX_ACCELERATION,
    MAX_DECELERATION,
    MAX_ANGULAR_ACCELERATION,
    STOP_DISTANCE,
    limit_velocity,
    limit_acceleration,
    calculate_safe_speed,
    calculate_risk_speed_limit,
    get_forward_clearance,
    requires_sensor_stop
)


class MotionController(Node):

    def __init__(self):
        super().__init__('motion_controller')

        self.dt = 0.1
        self.data_timeout = 0.5
        self.command_timeout = 0.5

        # Navigátor sebességjavaslata
        self.requested_linear = 0.0
        self.requested_angular = 0.0

        # Kimeneti sebesség
        self.current_linear = 0.0
        self.current_angular = 0.0

        # Érzékelési adatok
        self.scan = None
        self.assessment = None

        # Vészmegállás
        self.emergency_stop = False

        # Utolsó üzenetek időpontja
        self.last_command_time = None
        self.last_scan_time = None
        self.last_risk_time = None
        self.last_odom_time = None

        self.last_state = ''

        # Navigációs sebességparancs fogadása
        self.command_subscription = (
            self.create_subscription(
                Twist,
                '/cmd_vel_raw',
                self.command_callback,
                10
            )
        )

        self.scan_subscription = (
            self.create_subscription(
                LaserScan,
                '/scan',
                self.scan_callback,
                10
            )
        )

        self.risk_subscription = (
            self.create_subscription(
                String,
                '/risk_assessment',
                self.risk_callback,
                10
            )
        )

        self.odom_subscription = (
            self.create_subscription(
                Odometry,
                '/odom',
                self.odom_callback,
                10
            )
        )

        self.emergency_subscription = (
            self.create_subscription(
                Bool,
                '/emergency_stop',
                self.emergency_callback,
                10
            )
        )

        # Ellenőrzött sebességparancs
        self.cmd_publisher = (
            self.create_publisher(
                Twist,
                '/cmd_vel',
                10
            )
        )

        # Biztonsági állapot
        self.status_publisher = (
            self.create_publisher(
                String,
                '/safety_status',
                10
            )
        )

        self.timer = self.create_timer(
            self.dt,
            self.control
        )

        self.get_logger().info(
            'Biztonsági mozgásvezérlő elindult.'
        )

    def command_callback(self, msg):

        self.requested_linear = msg.linear.x
        self.requested_angular = msg.angular.z

        self.last_command_time = time.monotonic()

    def scan_callback(self, msg):

        self.scan = msg
        self.last_scan_time = time.monotonic()

    def risk_callback(self, msg):

        try:
            self.assessment = json.loads(msg.data)

        except json.JSONDecodeError:
            self.assessment = None
            return

        self.last_risk_time = time.monotonic()

    def odom_callback(self, msg):

        self.last_odom_time = time.monotonic()

    def emergency_callback(self, msg):

        self.emergency_stop = msg.data

        # Vészmegállás után új navigációs
        # parancs szükséges
        self.last_command_time = None

        if self.emergency_stop:

            self.stop('VESZMEGALLAS')

        else:

            self.stop('VESZMEGALLAS_FELOLDVA')

    def publish_velocity(self, linear, angular):

        msg = Twist()

        msg.linear.x = float(linear)
        msg.angular.z = float(angular)

        self.cmd_publisher.publish(msg)

    def publish_status(self, state):

        msg = String()

        msg.data = json.dumps({
            'state': state,
            'requested_linear': (
                self.requested_linear
                if math.isfinite(self.requested_linear)
                else None
            ),
            'requested_angular': (
                self.requested_angular
                if math.isfinite(self.requested_angular)
                else None
            ),
            'linear_speed': self.current_linear,
            'angular_speed': self.current_angular,
            'emergency_stop': self.emergency_stop
        })

        self.status_publisher.publish(msg)

        if state != self.last_state:

            self.last_state = state
            self.get_logger().info(state)

    def stop(self, state):

        # Biztonsági megállás azonnal
        self.current_linear = 0.0
        self.current_angular = 0.0

        self.publish_velocity(0.0, 0.0)
        self.publish_status(state)

    def data_available(self):

        now = time.monotonic()

        timestamps = [
            self.last_scan_time,
            self.last_risk_time,
            self.last_odom_time
        ]

        if any(t is None for t in timestamps):
            return False

        if any(
            now - t > self.data_timeout
            for t in timestamps
        ):
            return False

        if not isinstance(self.assessment, dict):
            return False

        if not self.assessment.get(
            'sensor_available',
            False
        ):
            return False

        return self.scan is not None

    def control(self):

        # Elsőbbséget élvez a vészmegállás
        if self.emergency_stop:

            self.stop('VESZMEGALLAS')
            return

        # Navigációs parancsidőtúllépés
        if self.last_command_time is None:

            self.stop('NINCS_NAVIGACIOS_PARANCS')
            return

        if (
            time.monotonic()
            - self.last_command_time
            > self.command_timeout
        ):

            self.stop('PARANCS_IDOTULLEPES')
            return

        # Érzékelési adatfolyam ellenőrzése
        if not self.data_available():

            self.stop('ERZEKELESI_ADATHIBA')
            return

        try:
            front = self.assessment['sectors']['front']

            risk = float(front['risk'])
            uncertainty = float(front['uncertainty'])
            missing_ratio = float(front['missing_ratio'])

            if not all(
                math.isfinite(value)
                and 0.0 <= value <= 1.0
                for value in [
                    risk,
                    uncertainty,
                    missing_ratio
                ]
            ):
                raise ValueError('Hibás kockázati adat')

        except (KeyError, TypeError, ValueError):

            self.stop('HIBAS_KOCKAZATI_ADAT')
            return

        # Bizonytalan érzékelés kezelése
        if requires_sensor_stop(
            missing_ratio,
            uncertainty
        ):

            self.stop('BIZONYTALAN_ERZEKELES')
            return

        # Érvénytelen sebességparancs
        if not (
            math.isfinite(self.requested_linear)
            and math.isfinite(self.requested_angular)
        ):

            self.stop('HIBAS_SEBESSEGPARANCS')
            return

        # Navigátor megállási parancsa
        if (
            self.requested_linear == 0.0
            and self.requested_angular == 0.0
        ):

            self.stop('MEGALLAS')
            return

        linear, angular = limit_velocity(
            self.requested_linear,
            self.requested_angular
        )

        # Robot előtti szabad távolság
        clearance = get_forward_clearance(
            self.scan.ranges,
            self.scan.angle_min,
            self.scan.angle_increment,
            self.scan.range_min,
            self.scan.range_max,
            ROBOT_RADIUS
        )

        # Közeli akadály esetén
        # a lineáris mozgás tiltása
        if (
            clearance <= STOP_DISTANCE
            and linear > 0.0
        ):

            self.stop('AKADALY_MIATTI_MEGALLAS')
            return

        # Távolságfüggő sebességkorlát
        safe_speed = calculate_safe_speed(
            clearance
        )

        # Kockázatfüggő sebességkorlát
        risk_speed = calculate_risk_speed_limit(
            risk,
            uncertainty
        )

        target_linear = min(
            linear,
            safe_speed,
            risk_speed
        )

        # Fokozatos sebességváltozás
        self.current_linear = limit_acceleration(
            self.current_linear,
            target_linear,
            self.dt,
            MAX_ACCELERATION,
            MAX_DECELERATION
        )

        self.current_angular = limit_acceleration(
            self.current_angular,
            angular,
            self.dt,
            MAX_ANGULAR_ACCELERATION,
            MAX_ANGULAR_ACCELERATION
        )

        # Biztonsági korlát elsőbbsége
        self.current_linear = min(
            self.current_linear,
            safe_speed,
            risk_speed
        )

        # Helyben fordulásnál nincs előrehaladás
        if linear == 0.0:
            self.current_linear = 0.0

        self.publish_velocity(
            self.current_linear,
            self.current_angular
        )

        if target_linear < linear - 0.001:

            self.publish_status(
                'BIZTONSAGI_LASSITAS'
            )

        else:

            self.publish_status(
                'NORMAL_MUKODES'
            )


def main(args=None):

    rclpy.init(args=args)

    node = MotionController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if rclpy.ok():
            node.publish_velocity(0.0, 0.0)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()