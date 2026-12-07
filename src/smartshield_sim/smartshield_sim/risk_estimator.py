import json
import math
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_msgs.msg import Float32

from smartshield_sim.risk_model import evaluate_sector


class RiskEstimator(Node):

    def __init__(self):
        super().__init__('risk_estimator')

        # Utolsó öt mérési üzenet
        self.history = deque(maxlen=5)

        self.last_scan_time = None
        self.scan_timeout = 0.5
        self.last_log_time = 0.0

        # Feliratkozás a LIDAR topicra
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Részletes kockázati adatok
        self.risk_publisher = self.create_publisher(
            String,
            '/risk_assessment',
            10
        )

        # Első szektor kockázata
        self.front_risk_publisher = (
            self.create_publisher(
                Float32,
                '/risk_level',
                10
            )
        )

        # LIDAR adatfolyam ellenőrzése
        self.timer = self.create_timer(
            0.1,
            self.check_scan_timeout
        )

        self.get_logger().info(
            'Kockázatbecslő elindult.'
        )

    def current_time(self):

        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )

    def create_sectors(self, msg):

        sectors = {
            'front': [],
            'left': [],
            'right': [],
            'rear_left': [],
            'rear_right': [],
        }

        for i in range(len(msg.ranges)):

            angle = (
                msg.angle_min
                + i * msg.angle_increment
            )

            angle = math.degrees(angle)

            # A 180 fokos ismétlődő végpont kihagyása
            if i == len(msg.ranges) - 1:
                if abs(angle - 180.0) < 0.001:
                    continue

            if -35.0 <= angle <= 35.0:
                sectors['front'].append(i)

            elif 35.0 < angle <= 100.0:
                sectors['left'].append(i)

            elif -100.0 <= angle < -35.0:
                sectors['right'].append(i)

            elif angle > 100.0:
                sectors['rear_left'].append(i)

            else:
                sectors['rear_right'].append(i)

        return sectors

    def scan_callback(self, msg):

        self.last_scan_time = self.current_time()

        ranges = list(msg.ranges)

        # Korábbi mérések tárolása
        self.history.append(ranges)

        sectors = self.create_sectors(msg)

        results = {}

        for name, indices in sectors.items():

            results[name] = evaluate_sector(
                ranges,
                indices,
                self.history,
                msg.range_min,
                msg.range_max
            )

        front = results['front']

        global_risk = max(
            result['risk']
            for result in results.values()
        )

        assessment = {
            'sensor_available': True,
            'front_risk': front['risk'],
            'global_risk': global_risk,
            'front_uncertainty': (
                front['uncertainty']
            ),
            'state': front['state'],
            'sectors': results,
        }

        self.publish_assessment(assessment)

        # Naplózás másodpercenként egyszer
        now = self.current_time()

        if now - self.last_log_time >= 1.0:

            self.last_log_time = now

            distance = front['min_distance']

            distance_text = (
                f'{distance:.2f} m'
                if distance is not None
                else 'Nincs adat'
            )

            self.get_logger().info(
                f"Távolság: {distance_text} | "
                f"Kockázat: {front['risk']:.3f} | "
                f"Bizonytalanság: "
                f"{front['uncertainty']:.3f} | "
                f"Állapot: {front['state']}"
            )

    def publish_assessment(self, assessment):

        msg = String()

        msg.data = json.dumps(
            assessment,
            ensure_ascii=False,
            allow_nan=False
        )

        self.risk_publisher.publish(msg)

        risk_msg = Float32()

        risk_msg.data = float(
            assessment['front_risk']
        )

        self.front_risk_publisher.publish(
            risk_msg
        )

    def check_scan_timeout(self):

        now = self.current_time()

        if self.last_scan_time is not None:
            if (
                now - self.last_scan_time
                <= self.scan_timeout
            ):
                return

        self.history.clear()

        # LIDAR adatfolyam hiánya
        assessment = {
            'sensor_available': False,
            'front_risk': 1.0,
            'global_risk': 1.0,
            'front_uncertainty': 1.0,
            'state': 'KRITIKUS',
            'sectors': {},
        }

        self.publish_assessment(assessment)

        if now - self.last_log_time >= 1.0:

            self.last_log_time = now

            self.get_logger().warning(
                'Nincs friss LIDAR adat!'
            )


def main(args=None):

    rclpy.init(args=args)

    node = RiskEstimator()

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