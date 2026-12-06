"""Send Open-RMF task requests (JSON on /task_api_requests).

    ros2 run wh_fleet dispatch <robot> <place> [<place> ...]

Each request is a 'patrol' task for one named robot: drive to the places in
order, once. Message format follows rmf_demos' dispatch_patrol script
(Apache-2.0) and the rmf_api_msgs robot_task_request schema.
"""
import json
import sys
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_task_msgs.msg import ApiRequest

FLEET = 'wh_amr'
QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                 reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


def patrol_request(robot, places, request_id=None):
    """(request_id, ApiRequest) for a one-round patrol of `places` by `robot`."""
    rid = request_id or f'patrol_{robot}_{uuid.uuid4().hex[:8]}'
    body = {'type': 'robot_task_request', 'robot': robot, 'fleet': FLEET,
            'request': {'unix_millis_earliest_start_time': 0,
                        'category': 'patrol',
                        'description': {'places': list(places), 'rounds': 1}}}
    msg = ApiRequest()
    msg.request_id = rid
    msg.json_msg = json.dumps(body)
    return rid, msg


def main():
    rclpy.init()
    node = rclpy.create_node('wh_dispatch')
    pub = node.create_publisher(ApiRequest, 'task_api_requests', QOS)
    robot, places = sys.argv[1], sys.argv[2:]
    rid, msg = patrol_request(robot, places)
    time.sleep(1.0)              # let discovery find the fleet adapter
    pub.publish(msg)
    print(f'sent {rid}: {robot} -> {places}')
    end = time.time() + 2.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
