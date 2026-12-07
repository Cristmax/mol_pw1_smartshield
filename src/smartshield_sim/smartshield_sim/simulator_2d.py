import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from smartshield_sim.world_config import (
    WORLD_WIDTH,
    WORLD_HEIGHT,
    START_X,
    START_Y,
    START_THETA,
    ROBOT_RADIUS,
    OBSTACLES
)

from smartshield_sim.safety_model import (
    limit_velocity
)


class Simulator2D(Node):

    def __init__(self):
        super().__init__('simulator_2d')

        # Pálya és akadályok
        self.world_width = WORLD_WIDTH
        self.world_height = WORLD_HEIGHT
        self.obstacles = OBSTACLES

        # Robot kezdőpozíciója
        self.x = START_X
        self.y = START_Y
        self.theta = START_THETA
        self.robot_radius = ROBOT_RADIUS

        # Kért sebességek
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # Szimuláció időlépése
        self.dt = 0.1
        self.substeps = 5

        # Parancsidőtúllépés
        self.command_timeout = 0.5
        self.last_command_time = None

        # Ütközési események
        self.collision_active = False
        self.collision_count = 0

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.odom_publisher = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        self.collision_publisher = (
            self.create_publisher(
                Bool,
                '/collision_detected',
                10
            )
        )

        self.timer = self.create_timer(
            self.dt,
            self.update_simulation
        )

        self.get_logger().info(
            'Biztonsági 2D szimuláció elindult.'
        )

    def cmd_vel_callback(self, msg):

        (
            self.linear_velocity,
            self.angular_velocity
        ) = limit_velocity(
            msg.linear.x,
            msg.angular.z
        )

        self.last_command_time = time.monotonic()

    def check_command_timeout(self):

        if self.last_command_time is None:

            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            return

        if (
            time.monotonic()
            - self.last_command_time
            > self.command_timeout
        ):

            if (
                self.linear_velocity != 0.0
                or self.angular_velocity != 0.0
            ):

                self.get_logger().warning(
                    'Sebességparancs időtúllépés!'
                )

            self.linear_velocity = 0.0
            self.angular_velocity = 0.0

    def check_collision(self, x, y):

        # Pályahatárok ellenőrzése
        if not (
            self.robot_radius
            <= x
            <= self.world_width - self.robot_radius
            and
            self.robot_radius
            <= y
            <= self.world_height - self.robot_radius
        ):
            return True

        # Akadályok ellenőrzése
        for ox, oy, width, height in self.obstacles:

            closest_x = max(
                ox,
                min(x, ox + width)
            )

            closest_y = max(
                oy,
                min(y, oy + height)
            )

            distance = math.hypot(
                x - closest_x,
                y - closest_y
            )

            if distance <= self.robot_radius:
                return True

        return False

    def publish_collision(self, collision):

        msg = Bool()
        msg.data = collision

        self.collision_publisher.publish(msg)

        if collision and not self.collision_active:

            self.collision_count += 1

            self.get_logger().warning(
                f'Ütközésveszély! Robot megállt. '
                f'Események: {self.collision_count}'
            )

        self.collision_active = collision

    def update_simulation(self):

        self.check_command_timeout()

        old_x = self.x
        old_y = self.y
        old_theta = self.theta

        step_dt = self.dt / self.substeps

        collision = False

        # Kisebb mozgási részlépések
        for _ in range(self.substeps):

            new_theta = (
                self.theta
                + self.angular_velocity * step_dt
            )

            new_x = (
                self.x
                + self.linear_velocity
                * math.cos(new_theta)
                * step_dt
            )

            new_y = (
                self.y
                + self.linear_velocity
                * math.sin(new_theta)
                * step_dt
            )

            if self.check_collision(
                new_x,
                new_y
            ):

                self.linear_velocity = 0.0
                self.angular_velocity = 0.0

                collision = True
                break

            self.x = new_x
            self.y = new_y
            self.theta = new_theta

        self.publish_collision(collision)

        # Ténylegesen végrehajtott mozgás
        actual_linear = (
            math.hypot(
                self.x - old_x,
                self.y - old_y
            )
            / self.dt
        )

        actual_angular = (
            self.theta - old_theta
        ) / self.dt

        # Szög normalizálása
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        # Odometry üzenet
        msg = Odometry()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y

        msg.pose.pose.orientation.z = (
            math.sin(self.theta / 2.0)
        )

        msg.pose.pose.orientation.w = (
            math.cos(self.theta / 2.0)
        )

        msg.twist.twist.linear.x = actual_linear
        msg.twist.twist.angular.z = actual_angular

        self.odom_publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = Simulator2D()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()