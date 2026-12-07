import math
import json
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool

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

        self.x = START_X
        self.y = START_Y
        self.theta = START_THETA
        self.speed = 0.0

        self.path_x = []
        self.path_y = []
        self.planned_x = []
        self.planned_y = []

        self.scan = None
        self.scan_pose = None
        self.scan_time = 0.0

        self.risk = 1.0
        self.uncertainty = 1.0
        self.risk_state = 'NINCS ADAT'
        self.risk_time = 0.0

        self.navigation = {}
        self.safety = {}

        self.collision_count = 0
        self.collision_active = False

        self.subscriptions_list = [
            self.create_subscription(
                Odometry, '/odom',
                self.odom_callback, 10
            ),
            self.create_subscription(
                LaserScan, '/scan',
                self.scan_callback, 10
            ),
            self.create_subscription(
                String, '/risk_assessment',
                self.risk_callback, 10
            ),
            self.create_subscription(
                Path, '/planned_path',
                self.path_callback, 10
            ),
            self.create_subscription(
                String, '/navigation_status',
                self.navigation_callback, 10
            ),
            self.create_subscription(
                String, '/safety_status',
                self.safety_callback, 10
            ),
            self.create_subscription(
                Bool, '/collision_detected',
                self.collision_callback, 10
            )
        ]

        plt.ion()

        self.fig, (
            self.ax, self.panel
        ) = plt.subplots(
            1, 2,
            figsize=(14, 8),
            gridspec_kw={'width_ratios': [3, 1.4]}
        )

        self.fig.tight_layout(pad=2)
        plt.show(block=False)

        self.get_logger().info(
            'SmartShield végleges vizualizáció elindult.'
        )

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        self.theta = 2.0 * math.atan2(z, w)
        self.speed = msg.twist.twist.linear.x

        if not self.path_x or (
            self.x != self.path_x[-1]
            or self.y != self.path_y[-1]
        ):
            self.path_x.append(self.x)
            self.path_y.append(self.y)

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_pose = (
            self.x, self.y, self.theta
        )
        self.scan_time = time.monotonic()

    def risk_callback(self, msg):
        try:
            data = json.loads(msg.data)

            self.risk = data['front_risk']
            self.uncertainty = data['front_uncertainty']
            self.risk_state = data['state']
            self.risk_time = time.monotonic()

        except (ValueError, KeyError, TypeError):
            return

    def path_callback(self, msg):
        self.planned_x = [
            p.pose.position.x for p in msg.poses
        ]
        self.planned_y = [
            p.pose.position.y for p in msg.poses
        ]

    def navigation_callback(self, msg):
        try:
            self.navigation = json.loads(msg.data)
        except ValueError:
            pass

    def safety_callback(self, msg):
        try:
            self.safety = json.loads(msg.data)
        except ValueError:
            pass

    def collision_callback(self, msg):
        if msg.data and not self.collision_active:
            self.collision_count += 1

        self.collision_active = msg.data

    def risk_color(self):
        if self.risk < 0.25:
            return 'green'
        if self.risk < 0.50:
            return 'gold'
        if self.risk < 0.75:
            return 'orange'
        return 'red'

    def draw_lidar(self):
        if self.scan is None:
            return

        if time.monotonic() - self.scan_time > 0.5:
            return

        x, y, theta = self.scan_pose

        segments = []
        px = []
        py = []

        for i, d in enumerate(self.scan.ranges):
            if not math.isfinite(d):
                continue

            if not self.scan.range_min <= d <= self.scan.range_max:
                continue

            angle = (
                theta
                + self.scan.angle_min
                + i * self.scan.angle_increment
            )

            ex = x + d * math.cos(angle)
            ey = y + d * math.sin(angle)

            segments.append([(x, y), (ex, ey)])

            if d < self.scan.range_max:
                px.append(ex)
                py.append(ey)

        self.ax.add_collection(
            LineCollection(
                segments,
                colors='green',
                linewidths=0.5,
                alpha=0.18
            )
        )

        self.ax.scatter(
            px, py,
            color='green',
            s=4,
            alpha=0.7
        )

    def draw_panel(self):
        self.panel.clear()
        self.panel.set_xlim(0, 1)
        self.panel.set_ylim(0, 1)
        self.panel.axis('off')

        self.panel.set_title('Rendszerállapot')

        if time.monotonic() - self.risk_time > 0.5:
            self.risk = 1.0
            self.uncertainty = 1.0
            self.risk_state = 'NINCS ADAT'

        color = self.risk_color()

        lines = [
            ('Kockázati állapot', self.risk_state),
            ('Navigáció', self.navigation.get(
                'state', 'NINCS ADAT'
            )),
            ('Biztonság', self.safety.get(
                'state', 'NINCS ADAT'
            )),
            ('Sebesség', f'{self.speed:.3f} m/s'),
            ('Kockázat', f'{self.risk:.3f}'),
            ('Bizonytalanság', f'{self.uncertainty:.3f}'),
            ('Céltávolság', (
                f"{self.navigation['distance_to_goal']:.2f} m"
                if 'distance_to_goal' in self.navigation
                else 'Nincs adat'
            )),
            ('Ütközési események', str(self.collision_count))
        ]

        y = 0.95

        for label, value in lines:
            self.panel.text(
                0.03, y,
                label,
                fontsize=10,
                fontweight='bold'
            )

            self.panel.text(
                0.03, y - 0.045,
                value,
                fontsize=10,
                color=color if label == 'Kockázati állapot'
                else 'black'
            )

            y -= 0.115

    def draw_world(self):
        self.ax.clear()

        self.ax.set_xlim(0, WORLD_WIDTH)
        self.ax.set_ylim(0, WORLD_HEIGHT)
        self.ax.set_aspect('equal')
        self.ax.set_title('SmartShield - Autonóm navigáció')
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.grid(True)

        for ox, oy, width, height in OBSTACLES:
            self.ax.add_patch(
                Rectangle(
                    (ox, oy), width, height,
                    color='red', alpha=0.45
                )
            )

        self.draw_lidar()

        self.ax.plot(
            self.planned_x,
            self.planned_y,
            color='orange',
            linestyle='--',
            linewidth=2,
            label='Tervezett út'
        )

        self.ax.plot(
            self.path_x,
            self.path_y,
            color='blue',
            linewidth=1.5,
            label='Megtett út'
        )

        if 'goal_x' in self.navigation:
            self.ax.scatter(
                self.navigation['goal_x'],
                self.navigation['goal_y'],
                marker='*',
                s=180,
                color='green',
                label='Célpozíció',
                zorder=7
            )

        self.draw_panel()

        color = self.risk_color()

        self.ax.add_patch(
            Circle(
                (self.x, self.y),
                ROBOT_RADIUS,
                color=color,
                zorder=5
            )
        )

        self.ax.arrow(
            self.x, self.y,
            0.4 * math.cos(self.theta),
            0.4 * math.sin(self.theta),
            head_width=0.12,
            head_length=0.12,
            color=color,
            zorder=6
        )

        self.ax.legend(loc='upper right')

        self.fig.canvas.draw_idle()
        plt.pause(0.01)


def main(args=None):
    rclpy.init(args=args)
    node = Visualizer2D()

    try:
        while rclpy.ok() and plt.fignum_exists(node.fig.number):

            for _ in range(30):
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