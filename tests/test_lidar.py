import math
import statistics
import time

import rclpy
from sensor_msgs.msg import LaserScan


def main():

    rclpy.init()
    node = rclpy.create_node('lidar_test')

    scans = []

    def callback(msg):
        scans.append(list(msg.ranges))

    subscription = node.create_subscription(
        LaserScan,
        '/scan',
        callback,
        10
    )

    # 20 mérési üzenet begyűjtése
    deadline = time.monotonic() + 10.0

    try:
        while (
            rclpy.ok()
            and len(scans) < 20
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

        if len(scans) < 20:
            print('HIBA: Nem érkezett elegendő adat.')
            return

        all_values = [
            value
            for scan in scans
            for value in scan
        ]

        missing = sum(
            not math.isfinite(value)
            for value in all_values
        )

        valid = len(all_values) - missing

        # Jobbra irányuló mérés
        right_values = [
            scan[90]
            for scan in scans
            if math.isfinite(scan[90])
        ]

        print('\n--- LIDAR TESZT ---')
        print('Üzenetek száma:', len(scans))
        print('Pontok száma:', len(scans[0]))
        print('Összes mérés:', len(all_values))
        print('Érvényes mérések:', valid)
        print('Hiányzó mérések:', missing)

        print(
            'Adatkiesés:',
            f'{100 * missing / len(all_values):.2f}%'
        )

        if right_values:

            print(
                'Jobbra mért átlag:',
                f'{statistics.mean(right_values):.4f} m'
            )

            if len(right_values) > 1:
                print(
                    'Jobbra mért szórás:',
                    f'{statistics.stdev(right_values):.4f} m'
                )

        print('-------------------')

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()