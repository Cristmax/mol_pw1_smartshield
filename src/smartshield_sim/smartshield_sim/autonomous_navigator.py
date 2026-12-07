import math
import json
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from smartshield_sim.world_config import ROBOT_RADIUS

from smartshield_sim.navigation_model import (
    normalize_angle,
    clamp,
    distance_to_goal,
    plan_path,
    choose_direction,
    is_segment_free
)


class AutonomousNavigator(Node):

    def __init__(self):
        super().__init__('autonomous_navigator')

        # Navigációs paraméterek
        self.declare_parameter('goal_x', 9.0)
        self.declare_parameter('goal_y', 9.0)
        self.declare_parameter('max_linear_speed', 0.4)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('risk_weight', 1.5)

        self.goal_x = self.get_parameter(
            'goal_x'
        ).value

        self.goal_y = self.get_parameter(
            'goal_y'
        ).value

        self.max_linear_speed = clamp(
            self.get_parameter(
                'max_linear_speed'
            ).value,
            0.0,
            0.5
        )

        self.max_angular_speed = clamp(
            self.get_parameter(
                'max_angular_speed'
            ).value,
            0.0,
            1.0
        )

        self.risk_weight = max(
            0.0,
            self.get_parameter(
                'risk_weight'
            ).value
        )

        # Robot állapota
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.last_odom_time = None
        self.last_scan_time = None
        self.last_risk_time = None

        self.data_timeout = 0.5

        # LIDAR adatok
        self.scan = None

        # Kockázati adatok
        self.assessment = None

        # Útvonal
        self.path = []
        self.waypoint_index = 0

        self.goal_tolerance = 0.15
        self.waypoint_tolerance = 0.10

        self.planning_attempted = False
        self.goal_reached = False
        self.last_state = ''

        # ROS 2 feliratkozások
        self.odom_subscription = (
            self.create_subscription(
                Odometry,
                '/odom',
                self.odom_callback,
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

        # Mozgásvezérlés
        self.cmd_publisher = (
            self.create_publisher(
                Twist,
                '/cmd_vel_raw',
                10
            )
        )

        # Tervezett útvonal publikálása
        self.path_publisher = (
            self.create_publisher(
                Path,
                '/planned_path',
                10
            )
        )

        # Navigációs állapot
        self.status_publisher = (
            self.create_publisher(
                String,
                '/navigation_status',
                10
            )
        )

        self.timer = self.create_timer(
            0.1,
            self.navigate
        )

        self.get_logger().info(
            f'Autonóm navigáció elindult. '
            f'Cél: ({self.goal_x}, {self.goal_y})'
        )

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        self.theta = 2.0 * math.atan2(z, w)

        self.last_odom_time = time.monotonic()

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

    def data_available(self):

        now = time.monotonic()

        timestamps = [
            self.last_odom_time,
            self.last_scan_time,
            self.last_risk_time
        ]

        if any(value is None for value in timestamps):
            return False

        if any(
            now - value > self.data_timeout
            for value in timestamps
        ):
            return False

        if not self.assessment:
            return False

        if not self.assessment.get(
            'sensor_available',
            False
        ):
            return False

        return self.scan is not None

    def publish_velocity(self, linear, angular):

        msg = Twist()

        msg.linear.x = float(linear)
        msg.angular.z = float(angular)

        self.cmd_publisher.publish(msg)

    def publish_status(self, state):

        msg = String()

        msg.data = json.dumps(
            {
                'state': state,
                'x': self.x,
                'y': self.y,
                'goal_x': self.goal_x,
                'goal_y': self.goal_y,
                'distance_to_goal': distance_to_goal(
                    self.x,
                    self.y,
                    self.goal_x,
                    self.goal_y
                ),
                'waypoint_index': self.waypoint_index,
                'waypoint_count': len(self.path),
                'goal_reached': self.goal_reached,
            }
        )

        self.status_publisher.publish(msg)

        if state != self.last_state:

            self.last_state = state
            self.get_logger().info(state)

    def stop(self, state):

        self.publish_velocity(0.0, 0.0)
        self.publish_status(state)

    def publish_path(self):

        msg = Path()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'odom'

        for x, y in self.path:

            pose = PoseStamped()
            pose.header = msg.header

            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_publisher.publish(msg)

    def create_path(self):

        self.path = plan_path(
            self.x,
            self.y,
            self.goal_x,
            self.goal_y
        )

        self.planning_attempted = True

        if not self.path:
            return False

        self.waypoint_index = min(
            1,
            len(self.path) - 1
        )

        self.get_logger().info(
            f'Útvonal elkészült: '
            f'{len(self.path)} útvonalpont.'
        )

        return True

    def get_forward_clearance(self):

        # A robot előtti mozgási folyosó
        corridor_width = ROBOT_RADIUS + 0.05

        clearance = math.inf

        for i, distance in enumerate(
            self.scan.ranges
        ):

            if not math.isfinite(distance):
                continue

            if not (
                self.scan.range_min
                <= distance
                <= self.scan.range_max
            ):
                continue

            if distance >= self.scan.range_max:
                continue

            angle = (
                self.scan.angle_min
                + i * self.scan.angle_increment
            )

            forward = distance * math.cos(angle)
            lateral = distance * math.sin(angle)

            if (
                forward > 0.0
                and abs(lateral) <= corridor_width
            ):

                clearance = min(
                    clearance,
                    forward - ROBOT_RADIUS
                )

        return clearance

    def navigate(self):

        # Cél elérése után megállás
        if self.goal_reached:

            self.stop('CEL_ELERVE')
            return

        # Friss érzékelési adatok ellenőrzése
        if not self.data_available():

            self.stop('VARAKOZAS_ADATOKRA')
            return

        sectors = self.assessment.get(
            'sectors',
            {}
        )

        front = sectors.get(
            'front',
            {}
        )

        missing_ratio = front.get(
            'missing_ratio',
            1.0
        )

        uncertainty = front.get(
            'uncertainty',
            1.0
        )

        front_risk = front.get(
            'risk',
            1.0
        )

        # Nagyfokú adatkiesés kezelése
        if (
            missing_ratio >= 0.5
            or uncertainty >= 0.8
        ):

            self.stop('BIZONYTALAN_ERZEKELES')
            return

        # Célpozíció ellenőrzése
        goal_distance = distance_to_goal(
            self.x,
            self.y,
            self.goal_x,
            self.goal_y
        )

        if goal_distance <= self.goal_tolerance:

            self.goal_reached = True
            self.stop('CEL_ELERVE')
            return

        # Globális útvonal létrehozása
        if not self.planning_attempted:

            if not self.create_path():

                self.stop('NINCS_UTVONAL')
                return

        if not self.path:

            self.stop('NINCS_UTVONAL')
            return

        self.publish_path()

        # Következő útvonalpont kiválasztása
        while self.waypoint_index < len(self.path) - 1:

            target_x, target_y = self.path[
                self.waypoint_index
            ]

            waypoint_distance = distance_to_goal(
                self.x,
                self.y,
                target_x,
                target_y
            )

            next_x, next_y = self.path[
                self.waypoint_index + 1
            ]

            if (
                waypoint_distance
                <= self.waypoint_tolerance
                and is_segment_free(
                    self.x,
                    self.y,
                    next_x,
                    next_y
                )
            ):

                self.waypoint_index += 1

            else:
                break

        target_x, target_y = self.path[
            self.waypoint_index
        ]

        waypoint_distance = distance_to_goal(
            self.x,
            self.y,
            target_x,
            target_y
        )

        target_heading = math.atan2(
            target_y - self.y,
            target_x - self.x
        )

        target_angle = normalize_angle(
            target_heading - self.theta
        )

        # Lokális kockázattudatos irányválasztás
        selected_angle = choose_direction(
            target_angle,
            sectors,
            self.risk_weight
        )

        if selected_angle is None:

            self.stop('NINCS_BIZTONSAGOS_IRANY')
            return

        # A lokális eltérés korlátozása
        # az útvonal követhetősége érdekében
        offset = normalize_angle(
            selected_angle - target_angle
        )

        offset = clamp(
            offset,
            -math.radians(10),
            math.radians(10)
        )

        # Útvonalpont közelében pontos célkövetés
        if waypoint_distance < 0.6:
            offset = 0.0

        # Nagy elfordulásnál közvetlen célkövetés
        if abs(target_angle) > math.radians(30):
            offset = 0.0

        selected_angle = normalize_angle(
            target_angle + offset
        )

        angular_speed = clamp(
            1.5 * selected_angle,
            -self.max_angular_speed,
            self.max_angular_speed
        )

        # Nagy irányeltérés esetén
        # először helyben fordulunk
        if abs(selected_angle) > math.radians(12):

            self.publish_velocity(
                0.0,
                angular_speed
            )

            self.publish_status('IRANYBEALLITAS')
            return

        # Robot előtti szabad távolság
        clearance = self.get_forward_clearance()

        if clearance <= 0.08:

            self.stop('AKADALY_ELŐTT_MEGALLAS')
            return

        # Kockázatfüggő sebesség
        risk_factor = max(
            0.2,
            1.0 - 0.8 * front_risk
        )

        uncertainty_factor = max(
            0.2,
            1.0 - uncertainty
        )

        linear_speed = (
            self.max_linear_speed
            * risk_factor
            * uncertainty_factor
        )

        # Lassítás az útvonalpont közelében
        linear_speed = min(
            linear_speed,
            waypoint_distance
        )

        # Lassítás a közeli akadály előtt
        if math.isfinite(clearance):

            linear_speed = min(
                linear_speed,
                max(0.0, clearance - 0.08)
            )

        # Rövid előretekintés a térképen
        predicted_theta = (
            self.theta
            + angular_speed * 0.1
        )

        next_x = (
            self.x
            + linear_speed
            * math.cos(predicted_theta)
            * 0.1
        )

        next_y = (
            self.y
            + linear_speed
            * math.sin(predicted_theta)
            * 0.1
        )

        if not is_segment_free(
            self.x,
            self.y,
            next_x,
            next_y
        ):

            # Visszafordulás az útvonal irányába
            correction = clamp(
                1.5 * target_angle,
                -self.max_angular_speed,
                self.max_angular_speed
            )

            self.publish_velocity(
                0.0,
                correction
            )

            self.publish_status(
                'UTVONAL_KORREKCIO'
            )

            return

        self.publish_velocity(
            linear_speed,
            angular_speed
        )

        self.publish_status('NAVIGACIO')


def main(args=None):

    rclpy.init(args=args)

    node = AutonomousNavigator()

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