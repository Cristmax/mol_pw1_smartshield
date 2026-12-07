import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from matplotlib.collections import LineCollection

from smartshield_sim.world_config import (
    WORLD_WIDTH,
    WORLD_HEIGHT,
    START_X,
    START_Y,
    START_THETA,
    ROBOT_RADIUS,
    OBSTACLES
)


class Visualizer2D(Node):

    def __init__(self):
        super().__init__('visualizer_2d')

        # Pálya és akadályok
        self.world_width = WORLD_WIDTH
        self.world_height = WORLD_HEIGHT
        self.obstacles = OBSTACLES

        # Robot adatai
        self.x = START_X
        self.y = START_Y
        self.theta = START_THETA
        self.robot_radius = ROBOT_RADIUS

        # Megtett útvonal
        self.path_x = []
        self.path_y = []

        # LIDAR mérési adatok
        self.scan_ranges = []
        self.scan_angle_min = 0.0
        self.scan_angle_increment = 0.0
        self.scan_range_min = 0.1
        self.scan_range_max = 5.0

        # Odometriai feliratkozás
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # LIDAR feliratkozás
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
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

        # Új pozíció eltárolása
        if not self.path_x or (
            self.x != self.path_x[-1]
            or self.y != self.path_y[-1]
        ):
            self.path_x.append(self.x)
            self.path_y.append(self.y)

    def scan_callback(self, msg):

        self.scan_ranges = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_increment = msg.angle_increment
        self.scan_range_min = msg.range_min
        self.scan_range_max = msg.range_max

    def draw_lidar(self):

        segments = []
        points_x = []
        points_y = []

        for i, distance in enumerate(self.scan_ranges):

            # Érvénytelen mérések kihagyása
            if not math.isfinite(distance):
                continue

            if not (
                self.scan_range_min
                <= distance
                <= self.scan_range_max
            ):
                continue

            # Sugár globális iránya
            angle = (
                self.theta
                + self.scan_angle_min
                + i * self.scan_angle_increment
            )

            # Sugár végpontja
            end_x = self.x + distance * math.cos(angle)
            end_y = self.y + distance * math.sin(angle)

            segments.append([
                (self.x, self.y),
                (end_x, end_y)
            ])

            # Érzékelt pontok
            if distance < self.scan_range_max:
                points_x.append(end_x)
                points_y.append(end_y)

        # LIDAR sugarak kirajzolása
        collection = LineCollection(
            segments,
            colors='green',
            linewidths=0.5,
            alpha=0.2
        )

        self.ax.add_collection(collection)

        # Mérési végpontok
        self.ax.scatter(
            points_x,
            points_y,
            color='green',
            s=5,
            alpha=0.8,
            label='LIDAR mérési pontok'
        )

    def draw_world(self):

        self.ax.clear()

        # Pálya beállítása
        self.ax.set_xlim(0, self.world_width)
        self.ax.set_ylim(0, self.world_height)
        self.ax.set_aspect('equal')
        self.ax.set_title('SmartShield - Geometriai LIDAR')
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

        # LIDAR megjelenítése
        self.draw_lidar()

        # Megtett útvonal
        self.ax.plot(
            self.path_x,
            self.path_y,
            'b--',
            linewidth=1,
            label='Megtett útvonal'
        )

        # Robot megjelenítése
        robot = Circle(
            (self.x, self.y),
            self.robot_radius,
            color='blue',
            zorder=5
        )

        self.ax.add_patch(robot)

        # Robot iránya
        self.ax.arrow(
            self.x,
            self.y,
            0.4 * math.cos(self.theta),
            0.4 * math.sin(self.theta),
            head_width=0.15,
            head_length=0.15,
            color='blue',
            zorder=6
        )

        # Robot aktuális pozíciója
        self.ax.text(
            0.02,
            0.98,
            f'X: {self.x:.2f} m\n'
            f'Y: {self.y:.2f} m\n'
            f'Irány: {math.degrees(self.theta) % 360:.1f}°',
            transform=self.ax.transAxes,
            verticalalignment='top'
        )

        self.ax.legend(loc='upper right')

        self.fig.canvas.draw_idle()
        plt.pause(0.01)


def main(args=None):

    rclpy.init(args=args)
    node = Visualizer2D()

    try:
        while (
            rclpy.ok()
            and plt.fignum_exists(node.fig.number)
        ):

            # Több üzenet feldolgozása rajzolás előtt
            for _ in range(10):
                if not rclpy.ok():
                    break
                rclpy.spin_once(node, timeout_sec=0.0)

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