import math
import json

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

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

        self.world_width = WORLD_WIDTH
        self.world_height = WORLD_HEIGHT
        self.obstacles = OBSTACLES

        self.x = START_X
        self.y = START_Y
        self.theta = START_THETA
        self.robot_radius = ROBOT_RADIUS

        self.path_x = []
        self.path_y = []

        # LIDAR adatok
        self.scan_ranges = []
        self.scan_angle_min = 0.0
        self.scan_angle_increment = 0.0
        self.scan_range_min = 0.1
        self.scan_range_max = 5.0

        self.last_scan_time = None

        # Kockázati adatok
        self.risk = 1.0
        self.uncertainty = 1.0
        self.state = 'NINCS ADAT'
        self.sectors = {}

        self.last_risk_time = None

        # ROS 2 feliratkozások
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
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

        # Grafikus felület
        plt.ion()

        self.fig, (
            self.ax,
            self.risk_ax
        ) = plt.subplots(
            1,
            2,
            figsize=(13, 7),
            gridspec_kw={
                'width_ratios': [3, 1]
            }
        )

        self.fig.tight_layout(pad=2.0)

        plt.show(block=False)

        self.get_logger().info(
            'SmartShield vizualizáció elindult.'
        )

    def current_time(self):

        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        self.theta = 2.0 * math.atan2(z, w)

        if not self.path_x or (
            self.x != self.path_x[-1]
            or self.y != self.path_y[-1]
        ):

            self.path_x.append(self.x)
            self.path_y.append(self.y)

    def scan_callback(self, msg):

        self.last_scan_time = self.current_time()

        self.scan_ranges = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_increment = (
            msg.angle_increment
        )

        self.scan_range_min = msg.range_min
        self.scan_range_max = msg.range_max

    def risk_callback(self, msg):

        try:
            data = json.loads(msg.data)

        except json.JSONDecodeError:
            return

        self.last_risk_time = self.current_time()

        self.risk = data['front_risk']
        self.uncertainty = data['front_uncertainty']
        self.state = data['state']
        self.sectors = data['sectors']

    def risk_color(self, risk):

        if risk < 0.25:
            return 'green'

        if risk < 0.50:
            return 'gold'

        if risk < 0.75:
            return 'orange'

        return 'red'

    def check_data_timeout(self):

        now = self.current_time()

        if (
            self.last_scan_time is None
            or now - self.last_scan_time > 0.5
        ):
            self.scan_ranges = []

        if (
            self.last_risk_time is None
            or now - self.last_risk_time > 0.5
        ):

            self.risk = 1.0
            self.uncertainty = 1.0
            self.state = 'NINCS ADAT'
            self.sectors = {}

    def draw_lidar(self):

        segments = []
        points_x = []
        points_y = []

        for i, distance in enumerate(
            self.scan_ranges
        ):

            if not math.isfinite(distance):
                continue

            if not (
                self.scan_range_min
                <= distance
                <= self.scan_range_max
            ):
                continue

            angle = (
                self.theta
                + self.scan_angle_min
                + i * self.scan_angle_increment
            )

            end_x = (
                self.x
                + distance * math.cos(angle)
            )

            end_y = (
                self.y
                + distance * math.sin(angle)
            )

            segments.append([
                (self.x, self.y),
                (end_x, end_y)
            ])

            if distance < self.scan_range_max:

                points_x.append(end_x)
                points_y.append(end_y)

        collection = LineCollection(
            segments,
            colors='green',
            linewidths=0.5,
            alpha=0.2
        )

        self.ax.add_collection(collection)

        self.ax.scatter(
            points_x,
            points_y,
            color='green',
            s=5,
            alpha=0.8
        )

    def draw_risk_panel(self):

        self.risk_ax.clear()

        self.risk_ax.set_xlim(0, 1)
        self.risk_ax.set_ylim(0, 1)
        self.risk_ax.axis('off')

        self.risk_ax.set_title(
            'Kockázatbecslés',
            fontsize=14
        )

        color = self.risk_color(self.risk)

        # Aktuális állapot
        self.risk_ax.text(
            0.5,
            0.94,
            self.state,
            color=color,
            fontsize=15,
            fontweight='bold',
            ha='center'
        )

        # Első szektor kockázata
        self.risk_ax.text(
            0.5,
            0.85,
            f'Kockázat: {self.risk:.3f}',
            fontsize=13,
            ha='center'
        )

        self.risk_ax.add_patch(
            Rectangle(
                (0.05, 0.76),
                0.9,
                0.05,
                color='lightgray'
            )
        )

        self.risk_ax.add_patch(
            Rectangle(
                (0.05, 0.76),
                0.9 * self.risk,
                0.05,
                color=color
            )
        )

        # Mérési bizonytalanság
        self.risk_ax.text(
            0.5,
            0.68,
            f'Bizonytalanság: '
            f'{self.uncertainty:.3f}',
            fontsize=11,
            ha='center'
        )

        self.risk_ax.add_patch(
            Rectangle(
                (0.05, 0.60),
                0.9,
                0.04,
                color='lightgray'
            )
        )

        self.risk_ax.add_patch(
            Rectangle(
                (0.05, 0.60),
                0.9 * self.uncertainty,
                0.04,
                color='purple'
            )
        )

        labels = {
            'front': 'Előre',
            'left': 'Balra',
            'right': 'Jobbra',
            'rear_left': 'Bal hátra',
            'rear_right': 'Jobb hátra',
        }

        y = 0.52

        for name, label in labels.items():

            if name in self.sectors:

                risk = self.sectors[name]['risk']

                self.risk_ax.text(
                    0.05,
                    y,
                    f'{label}: {risk:.3f}',
                    color=self.risk_color(risk),
                    fontsize=11
                )

            else:

                self.risk_ax.text(
                    0.05,
                    y,
                    f'{label}: Nincs adat',
                    fontsize=10
                )

            y -= 0.09

    def draw_world(self):

        self.check_data_timeout()

        self.ax.clear()

        self.ax.set_xlim(0, self.world_width)
        self.ax.set_ylim(0, self.world_height)
        self.ax.set_aspect('equal')

        self.ax.set_title(
            'SmartShield - Kockázattudatos robot'
        )

        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.grid(True)

        # Akadályok
        for ox, oy, width, height in self.obstacles:

            self.ax.add_patch(
                Rectangle(
                    (ox, oy),
                    width,
                    height,
                    color='red',
                    alpha=0.5
                )
            )

        self.draw_lidar()

        # Megtett útvonal
        self.ax.plot(
            self.path_x,
            self.path_y,
            'b--',
            linewidth=1
        )

        color = self.risk_color(self.risk)

        # Robot színe a kockázattól függ
        self.ax.add_patch(
            Circle(
                (self.x, self.y),
                self.robot_radius,
                color=color,
                zorder=5
            )
        )

        # Robot iránya
        self.ax.arrow(
            self.x,
            self.y,
            0.4 * math.cos(self.theta),
            0.4 * math.sin(self.theta),
            head_width=0.15,
            head_length=0.15,
            color=color,
            zorder=6
        )

        self.ax.text(
            0.02,
            0.98,
            f'X: {self.x:.2f} m\n'
            f'Y: {self.y:.2f} m\n'
            f'Irány: '
            f'{math.degrees(self.theta) % 360:.1f}°',
            transform=self.ax.transAxes,
            verticalalignment='top'
        )

        self.draw_risk_panel()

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

            for _ in range(10):

                if not rclpy.ok():
                    break

                rclpy.spin_once(
                    node,
                    timeout_sec=0.0
                )

            if rclpy.ok():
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