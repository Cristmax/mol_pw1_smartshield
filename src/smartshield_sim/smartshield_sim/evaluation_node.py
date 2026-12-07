import csv
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool

from smartshield_sim.world_config import (
    WORLD_WIDTH,
    WORLD_HEIGHT,
    ROBOT_RADIUS,
    OBSTACLES
)


class EvaluationNode(Node):

    def __init__(self):
        super().__init__('evaluation_node')

        self.declare_parameter('mode', 'risk_aware')
        self.declare_parameter('scenario', 'ideal')
        self.declare_parameter('timeout', 240.0)
        self.declare_parameter(
            'output_dir',
            str(Path.home() / 'smartshield_ws/results')
        )

        self.mode = self.get_parameter('mode').value
        self.scenario = self.get_parameter('scenario').value
        self.timeout = self.get_parameter('timeout').value

        self.output_dir = Path(
            self.get_parameter('output_dir').value
        ).expanduser()

        self.output_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        self.created = time.monotonic()
        self.start_time = None
        self.finished = False

        self.last_position = None
        self.path_length = 0.0
        self.speed = 0.0
        self.max_speed = 0.0
        self.min_clearance = math.inf

        self.risk = 1.0
        self.uncertainty = 1.0
        self.risk_time = None

        self.risk_samples = []
        self.uncertainty_samples = []

        self.collision_count = 0
        self.collision_active = False

        self.distance_to_goal = None
        self.navigation_state = ''
        self.safety_state = ''

        self.rows = []

        self.subscriptions_list = [
            self.create_subscription(
                Odometry, '/odom',
                self.odom_callback, 10
            ),
            self.create_subscription(
                String, '/risk_assessment',
                self.risk_callback, 10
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

        self.timer = self.create_timer(
            0.1,
            self.sample
        )

        self.get_logger().info(
            f'Teljesítménymérés: '
            f'{self.mode}, {self.scenario}'
        )

    def geometric_clearance(self, x, y):

        clearance = min(
            x, y,
            WORLD_WIDTH - x,
            WORLD_HEIGHT - y
        ) - ROBOT_RADIUS

        for ox, oy, width, height in OBSTACLES:
            cx = max(ox, min(x, ox + width))
            cy = max(oy, min(y, oy + height))

            d = math.hypot(
                x - cx,
                y - cy
            ) - ROBOT_RADIUS

            clearance = min(clearance, d)

        return clearance

    def odom_callback(self, msg):

        if self.finished:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        self.speed = abs(
            msg.twist.twist.linear.x
        )

        if self.start_time is not None:

            if self.last_position is not None:
                self.path_length += math.hypot(
                    x - self.last_position[0],
                    y - self.last_position[1]
                )

            self.max_speed = max(
                self.max_speed,
                self.speed
            )

            self.min_clearance = min(
                self.min_clearance,
                self.geometric_clearance(x, y)
            )

        self.last_position = (x, y)

    def risk_callback(self, msg):
        try:
            data = json.loads(msg.data)
            self.risk = float(data['front_risk'])
            self.uncertainty = float(
                data['front_uncertainty']
            )
            self.risk_time = time.monotonic()

        except (ValueError, KeyError, TypeError):
            return

    def safety_callback(self, msg):
        try:
            self.safety_state = json.loads(
                msg.data
            ).get('state', '')
        except ValueError:
            pass

    def collision_callback(self, msg):

        if (
            self.start_time is not None
            and not self.finished
            and msg.data
            and not self.collision_active
        ):
            self.collision_count += 1

        self.collision_active = msg.data

    def navigation_callback(self, msg):

        if self.finished:
            return

        try:
            data = json.loads(msg.data)
            self.navigation_state = data['state']
            self.distance_to_goal = data['distance_to_goal']

        except (ValueError, KeyError, TypeError):
            return

        # Mérési idő kezdete
        if self.start_time is None:

            if self.navigation_state in (
                'NAVIGACIO',
                'IRANYBEALLITAS',
                'UTVONAL_KORREKCIO',
                'CEL_ELERVE',
                'NINCS_UTVONAL'
            ):
                self.start_time = time.monotonic()

        # Befejezési feltételek
        if data.get('goal_reached', False):
            self.finish(True, 'CEL_ELERVE')

        elif self.navigation_state == 'NINCS_UTVONAL':
            self.finish(False, 'NINCS_UTVONAL')

    def sample(self):

        if self.finished:
            return

        now = time.monotonic()

        if self.start_time is None:

            if now - self.created > 30.0:
                self.finish(False, 'INDITASI_IDOTULLEPES')

            return

        elapsed = now - self.start_time

        if (
            self.risk_time is None
            or now - self.risk_time > 0.5
        ):
            self.risk = 1.0
            self.uncertainty = 1.0

        self.risk_samples.append(self.risk)
        self.uncertainty_samples.append(
            self.uncertainty
        )

        x, y = (
            self.last_position
            if self.last_position is not None
            else (None, None)
        )

        self.rows.append({
            'time_s': round(elapsed, 4),
            'x_m': x,
            'y_m': y,
            'speed_mps': self.speed,
            'risk': self.risk,
            'uncertainty': self.uncertainty,
            'path_length_m': self.path_length,
            'distance_to_goal_m': self.distance_to_goal,
            'navigation_state': self.navigation_state,
            'safety_state': self.safety_state,
            'collision_events': self.collision_count
        })

        if elapsed >= self.timeout:
            self.finish(False, 'IDOTULLEPES')

    def finish(self, success, reason):

        if self.finished:
            return

        self.finished = True

        duration = (
            time.monotonic() - self.start_time
            if self.start_time is not None
            else 0.0
        )

        n = len(self.risk_samples)

        average_risk = (
            sum(self.risk_samples) / n
            if n else None
        )

        average_uncertainty = (
            sum(self.uncertainty_samples) / n
            if n else None
        )

        critical_ratio = (
            100.0 * sum(
                r >= 0.75 for r in self.risk_samples
            ) / n
            if n else None
        )

        run_id = str(time.time_ns())

        summary = {
            'run_id': run_id,
            'mode': self.mode,
            'scenario': self.scenario,
            'success': int(success),
            'reason': reason,
            'duration_s': round(duration, 4),
            'path_length_m': self.path_length,
            'average_speed_mps': (
                self.path_length / duration
                if duration > 0 else 0.0
            ),
            'max_speed_mps': self.max_speed,
            'min_clearance_m': (
                self.min_clearance
                if math.isfinite(self.min_clearance)
                else None
            ),
            'average_risk': average_risk,
            'average_uncertainty': average_uncertainty,
            'critical_ratio_pct': critical_ratio,
            'collision_events': self.collision_count,
            'final_goal_distance_m': self.distance_to_goal
        }

        summary_file = self.output_dir / 'summary.csv'

        write_header = (
            not summary_file.exists()
            or summary_file.stat().st_size == 0
        )

        with summary_file.open(
            'a', newline='', encoding='utf-8'
        ) as f:

            writer = csv.DictWriter(
                f,
                fieldnames=list(summary)
            )

            if write_header:
                writer.writeheader()

            writer.writerow(summary)

        if self.rows:

            detail_file = self.output_dir / (
                f'run_{run_id}.csv'
            )

            with detail_file.open(
                'w', newline='', encoding='utf-8'
            ) as f:

                writer = csv.DictWriter(
                    f,
                    fieldnames=list(self.rows[0])
                )

                writer.writeheader()
                writer.writerows(self.rows)

        self.get_logger().info(
            '\n--- MÉRÉSI EREDMÉNY ---\n'
            + json.dumps(
                summary,
                indent=2,
                ensure_ascii=False
            )
        )

        self.get_logger().info(
            f'Eredmények mentve: {summary_file}'
        )


def main(args=None):

    rclpy.init(args=args)
    node = EvaluationNode()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

    except KeyboardInterrupt:
        pass

    finally:

        if not node.finished:
            node.finish(False, 'MEGSZAKITVA')

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()