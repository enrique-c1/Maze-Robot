#!/usr/bin/env python3
"""Send a named route from config/waypoints.yaml to Nav2's waypoint follower.

Needs the sim and nav.launch.py running. Usage:
    python3 src/maze_robot/scripts/follow_waypoints.py patrol
"""
import math
import os
import sys
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node

HERE = os.path.dirname(os.path.abspath(__file__))
WAYPOINT_FILE = os.path.normpath(os.path.join(HERE, "..", "config", "waypoints.yaml"))


def load_route(name):
    with open(WAYPOINT_FILE) as f:
        routes = yaml.safe_load(f)["routes"]
    if name not in routes:
        sys.exit(f"Unknown route '{name}'. Choices: {', '.join(routes)}")
    return routes[name]


def make_poses(points):
    """[[x, y(, yaw_deg)], ...] -> PoseStamped list, each facing the next waypoint by default."""
    poses, last_yaw = [], 0.0
    for i, p in enumerate(points):
        x, y = float(p[0]), float(p[1])
        if len(p) > 2:
            yaw = math.radians(float(p[2]))
        elif i + 1 < len(points):
            yaw = math.atan2(float(points[i + 1][1]) - y, float(points[i + 1][0]) - x)
        else:
            yaw = last_yaw
        last_yaw = yaw
        pose = PoseStamped()
        pose.header.frame_id = "map"   # stamp stays 0, which means "use the latest transform"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        poses.append(pose)
    return poses


def main():
    route_name = sys.argv[1] if len(sys.argv) > 1 else "patrol"
    poses = make_poses(load_route(route_name))

    rclpy.init()
    node = Node("follow_waypoints_client")
    log = node.get_logger()
    client = ActionClient(node, FollowWaypoints, "follow_waypoints")
    log.info("Waiting for the /follow_waypoints action server...")
    client.wait_for_server()

    goal = FollowWaypoints.Goal()
    goal.poses = poses

    def on_feedback(msg):
        log.info(f"heading to waypoint {msg.feedback.current_waypoint + 1} of {len(poses)}")

    send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, send_future)
    handle = send_future.result()
    if not handle.accepted:
        log.error("Route was rejected")
        rclpy.shutdown()
        return

    log.info(f"Route '{route_name}' accepted ({len(poses)} waypoints)")
    started = time.time()
    result_future = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result_future)
    except KeyboardInterrupt:
        log.warn("Ctrl+C: cancelling the route")
        rclpy.spin_until_future_complete(node, handle.cancel_goal_async())
        rclpy.shutdown()
        return

    wrapped = result_future.result()
    missed = [getattr(m, "index", "?") for m in wrapped.result.missed_waypoints]
    status = "SUCCEEDED" if wrapped.status == GoalStatus.STATUS_SUCCEEDED else f"status {wrapped.status}"
    log.info(f"Finished in {time.time() - started:.0f} s: {status}, "
             f"missed waypoints (0-based): {missed if missed else 'none'}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()