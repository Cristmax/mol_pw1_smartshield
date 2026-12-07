import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from smartshield_sim.ray_casting import cast_ray


class GeometricLidar(Node):

    def __init__(self):
        super().__init__('geometric_lidar')

        # Robot aktuális pozíciója
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.odom_received = False

        # LIDAR paraméterei
        self.range_min = 0.1
        self.range_max = 5.0
        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.num_readings = 361

        self.angle_increment = (
            (self.angle_max - self.angle_min)
            / (self.num_readings - 1)
        )

        # Mérési zaj és adatkiesés paraméterei
        self.declare_parameter('noise_std', 0.0)
        self.declare_parameter(
            'dropout_probability', 0.0
        )

        # Feliratkozás az odometria topicra
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # LIDAR adatok publikálása
        self.scan_publisher = self.create_publisher(
            LaserScan,
            '/scan',
            10
        )

        # Mérési frekvencia: 10 Hz
        self.timer = self.create_timer(
            0.1,
            self.publish_scan
        )

        self.get_logger().info(
            'Geometriai LIDAR elindult.'
        )

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        self.theta = 2.0 * math.atan2(z, w)
        self.odom_received = True

    def apply_measurement_error(
        self,
        distance,
        noise_std,
        dropout_probability
    ):

        # Véletlenszerű mérési adatkiesés
        if random.random() < dropout_probability:
            return float('nan')

        # Mérési tartományon kívüli akadály
        if distance >= self.range_max:
            return self.range_max

        # Gauss-eloszlású mérési zaj
        if noise_std > 0.0:
            distance += random.gauss(
                0.0,
                noise_std
            )

        # Mérési tartomány betartása
        distance = max(
            self.range_min,
            min(self.range_max, distance)
        )

        return distance

    def publish_scan(self):

        # Várakozás az első pozícióüzenetre
        if not self.odom_received:
            return

        # Aktuális paraméterek beolvasása
        noise_std = self.get_parameter(
            'noise_std'
        ).value

        dropout_probability = self.get_parameter(
            'dropout_probability'
        ).value

        # Paraméterek megengedett tartománya
        noise_std = max(0.0, noise_std)

        dropout_probability = max(
            0.0,
            min(1.0, dropout_probability)
        )

        # LaserScan üzenet létrehozása
        scan = LaserScan()

        scan.header.stamp = (
            self.get_clock().now().to_msg()
        )

        scan.header.frame_id = 'base_link'

        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment

        scan.range_min = self.range_min
        scan.range_max = self.range_max

        scan.scan_time = 0.1
        scan.time_increment = 0.0

        ranges = []

        # LIDAR sugarak kiszámítása
        for i in range(self.num_readings):

            local_angle = (
                self.angle_min
                + i * self.angle_increment
            )

            global_angle = self.theta + local_angle

            # Ideális geometriai távolság
            distance = cast_ray(
                self.x,
                self.y,
                global_angle,
                self.range_max
            )

            # Mérési bizonytalanság alkalmazása
            distance = self.apply_measurement_error(
                distance,
                noise_std,
                dropout_probability
            )

            ranges.append(distance)

        scan.ranges = ranges

        self.scan_publisher.publish(scan)


def main(args=None):

    rclpy.init(args=args)
    node = GeometricLidar()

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