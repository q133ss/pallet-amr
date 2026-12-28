#!/usr/bin/env python3
"""Проверяет доставку по положениям моделей Gazebo и результату действия ROS."""

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PolygonStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from warehouse_amr.action import Deliver


class Verification(Node):
    def __init__(self):
        super().__init__('verify_warehouse_mission')
        self.started = None
        self.finished = None
        self.failure = None
        self.cart = None
        self.robot = None
        self.obstacle = None
        self.max_lift = 0.0
        self.max_footprint = 0.0
        self.transit = []
        self.phases = []
        self.battery = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, '/warehouse/truth/cart_3', self.track_cart, 10)
        self.create_subscription(TFMessage, '/warehouse/truth/robot', self.track_robot, 10)
        self.create_subscription(TFMessage, '/warehouse/truth/obstacle', self.track_obstacle, 10)
        self.create_subscription(PolygonStamped, '/local_costmap/published_footprint', self.track_footprint, 10)
        self.create_subscription(String, '/warehouse/status', self.status, qos)
        self.create_subscription(BatteryState, '/warehouse/battery', self.track_battery, qos)
        self.client = ActionClient(self, Deliver, '/warehouse/deliver')

    def status(self, message):
        state = json.loads(message.data)
        phase = state['phase']
        if state['cargo'] == 3:
            self.phases.append(phase)
            print(f"{state['sim_time']:7.1f}  {phase:15} {state['detail']}", flush=True)
            if phase == 'TO_PICKUP':
                self.started = state['sim_time']
            if phase == 'DOCKED':
                self.finished = state['sim_time']
            if phase in ('FAILED', 'CANCELED'):
                self.failure = state['detail']

    def track_cart(self, message):
        if message.transforms:
            vector = message.transforms[0].transform.translation
            self.cart = vector.x, vector.y, vector.z
            self.max_lift = max(vector.z, self.max_lift)

    def track_robot(self, message):
        if message.transforms:
            vector = message.transforms[0].transform.translation
            self.robot = vector.x, vector.y
            if self.phases and self.phases[-1] == 'IN_TRANSIT':
                self.transit.append(self.robot)

    def track_battery(self, message):
        self.battery = message.power_supply_status

    def track_obstacle(self, message):
        if message.transforms:
            vector = message.transforms[0].transform.translation
            self.obstacle = vector.x, vector.y

    def track_footprint(self, message):
        points = message.polygon.points
        if len(points) >= 3:
            area = abs(sum(a.x * b.y - a.y * b.x for a, b in zip(points, points[1:] + points[:1]))) / 2
            self.max_footprint = max(self.max_footprint, area)

    def spin_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.1)
        if not predicate():
            raise RuntimeError('Истекло время ожидания данных проверки')

    def dispatch(self):
        accepted = self.client.send_goal_async(Deliver.Goal(cargo_id=3, destination='B'))
        self.spin_until(accepted.done, 10)
        if not accepted.result().accepted:
            raise RuntimeError('Диспетчер отклонил проверочное задание')
        result = accepted.result().get_result_async()
        self.spin_until(result.done, 240)
        reply = result.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(reply.result.message)

    def run(self, observe=False):
        self.spin_until(lambda: self.client.server_is_ready() and self.cart and self.robot, 45)
        if observe:
            print('Ожидание команды доставки груза № 03 в зону B.', flush=True)
            self.spin_until(lambda: self.finished is not None or self.failure, 300)
            if self.failure:
                raise RuntimeError(self.failure)
        else:
            self.dispatch()
        self.spin_until(lambda: self.finished and
                        self.battery == BatteryState.POWER_SUPPLY_STATUS_CHARGING, 6)
        route_at_obstacle = []
        if self.obstacle is not None:
            obstacle_x, obstacle_y = self.obstacle
            route_at_obstacle = [abs(y - obstacle_y) for x, y in self.transit if abs(x - obstacle_x) < .20]
        checks = {
            'vision_confirmed': 'ALIGNING' in self.phases,
            'lifted_clear_of_floor': self.max_lift > .10,
            'nav2_used_loaded_footprint': self.max_footprint > .9,
            'obstacle_bypassed': ('AISLE_OBSTACLE' in self.phases and self.obstacle is not None
                                 and math.dist(self.obstacle, (6.70, -2.39)) < .07 and bool(route_at_obstacle)
                                 and min(route_at_obstacle) > .71),
            'cargo_set_down_in_b': 'DELIVERED' in self.phases and abs(self.cart[2]) < .025
            and math.dist(self.cart[:2], (10.15, -2.36)) < .22,
            'robot_back_and_charging': 'DOCKED' in self.phases and math.hypot(*self.robot) < .22,
        }
        return {
            'pass': all(checks.values()),
            'checks': checks,
            'elapsed_sim_s': round(self.finished - self.started, 2),
            'max_carrier_lift_m': round(self.max_lift, 3),
            'loaded_footprint_m2': round(self.max_footprint, 3),
            'min_lateral_offset_at_obstacle_m': round(min(route_at_obstacle), 3) if route_at_obstacle else None,
            'final_carrier_xyz_m': [round(p, 3) for p in self.cart],
            'final_robot_xy_m': [round(p, 3) for p in self.robot],
            'phases': self.phases,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--observe', action='store_true', help='проверить команду, отправленную из другого терминала')
    parser.add_argument('report', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Verification()
    try:
        report = node.run(observe=args.observe)
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        print(json.dumps(report, indent=2))
        return 0 if report['pass'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
