import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from smartshield_sim.world_config import (
    WORLD_WIDTH,
    WORLD_HEIGHT,
    START_X,
    START_Y,
    START_THETA,
    ROBOT_RADIUS,
    OBSTACLES
)

class Simulator2D(Node):

    def __init__(self):
        super().__init__('simulator_2d')

        # Pálya mérete méterben
        self.world_width = WORLD_WIDTH
        self.world_height = WORLD_HEIGHT

        # Akadályok
        self.obstacles = OBSTACLES

        # Robot kezdőpozíciója
        self.x = START_X
        self.y = START_Y
        self.theta = START_THETA

        # Robot sugara
        self.robot_radius = ROBOT_RADIUS

        # Sebességek
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # Szimuláció időlépése
        self.dt = 0.1

        # ROS 2 feliratkozás
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Pozíció publikálása
        self.odom_publisher = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        self.timer = self.create_timer(
            self.dt,
            self.update_simulation
        )

        self.get_logger().info('2D szimuláció elindult.')

    def cmd_vel_callback(self, msg):
        self.linear_velocity = msg.linear.x
        self.angular_velocity = msg.angular.z

    def check_collision(self, x, y):

        for ox, oy, width, height in self.obstacles:

            # Az akadály robothoz legközelebbi pontja
            closest_x = max(ox, min(x, ox + width))
            closest_y = max(oy, min(y, oy + height))

            # Távolság a robot középpontjától
            distance = math.hypot(
                x - closest_x,
                y - closest_y
            )

            # Ütközés ellenőrzése
            if distance <= self.robot_radius:
                return True

        return False

    def update_simulation(self):

        # Robot irányának frissítése
        self.theta += self.angular_velocity * self.dt

        # Robot pozíciójának frissítése
        new_x = self.x + (
            self.linear_velocity * math.cos(self.theta) * self.dt
        )

        new_y = self.y + (
            self.linear_velocity * math.sin(self.theta) * self.dt
        )

        # Pályahatárok ellenőrzése
        new_x = max(
            self.robot_radius,
            min(self.world_width - self.robot_radius, new_x)
        )

        new_y = max(
            self.robot_radius,
            min(self.world_height - self.robot_radius, new_y)
        )

        # Ütközés ellenőrzése
        if self.check_collision(new_x, new_y):
            self.linear_velocity = 0.0
            self.get_logger().warning(
                'Ütközésveszély! Robot megállt.'
            )
        else:
            self.x = new_x
            self.y = new_y

        # Odometry üzenet létrehozása
        msg = Odometry()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y

        msg.pose.pose.orientation.z = math.sin(self.theta / 2)
        msg.pose.pose.orientation.w = math.cos(self.theta / 2)

        msg.twist.twist.linear.x = self.linear_velocity
        msg.twist.twist.angular.z = self.angular_velocity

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