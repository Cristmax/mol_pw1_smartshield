import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle


class Visualizer2D(Node):

    def __init__(self):
        super().__init__('visualizer_2d')

        # Pálya mérete
        self.world_width = 10.0
        self.world_height = 10.0

        # Akadályok
        self.obstacles = [
            (3.0, 2.0, 2.0, 2.0),
            (6.0, 3.0, 2.0, 3.0),
            (2.0, 7.0, 3.0, 1.0),
        ]

        # Robot adatai
        self.x = 1.0
        self.y = 1.0
        self.theta = 0.0
        self.robot_radius = 0.2

        # Megtett útvonal
        self.path_x = []
        self.path_y = []

        # Feliratkozás az odometria topicra
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Grafikus ablak létrehozása
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(8, 8))
        plt.show(block=False)

        self.get_logger().info(
            '2D vizualizáció elindult.'
        )

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        self.theta = 2.0 * math.atan2(z, w)

        self.path_x.append(self.x)
        self.path_y.append(self.y)

    def draw_world(self):

        self.ax.clear()

        # Pálya beállítása
        self.ax.set_xlim(0, self.world_width)
        self.ax.set_ylim(0, self.world_height)
        self.ax.set_aspect('equal')
        self.ax.set_title('SmartShield - 2D szimuláció')
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.grid(True)

        # Akadályok megjelenítése
        for ox, oy, width, height in self.obstacles:
            obstacle = Rectangle(
                (ox, oy),
                width,
                height,
                color='red',
                alpha=0.5
            )
            self.ax.add_patch(obstacle)

        # Megtett útvonal megjelenítése
        self.ax.plot(
            self.path_x,
            self.path_y,
            'b--',
            linewidth=1
        )

        # Robot megjelenítése
        robot = Circle(
            (self.x, self.y),
            self.robot_radius,
            color='blue'
        )
        self.ax.add_patch(robot)

        # Robot irányának megjelenítése
        self.ax.arrow(
            self.x,
            self.y,
            0.4 * math.cos(self.theta),
            0.4 * math.sin(self.theta),
            head_width=0.15,
            head_length=0.15,
            color='blue'
        )

        self.fig.canvas.draw_idle()
        plt.pause(0.01)


def main(args=None):
    rclpy.init(args=args)

    node = Visualizer2D()

    try:
        while rclpy.ok() and plt.fignum_exists(node.fig.number):
            rclpy.spin_once(node, timeout_sec=0.1)
            node.draw_world()

    except KeyboardInterrupt:
        pass

    finally:
        plt.close('all')
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
