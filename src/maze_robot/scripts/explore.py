#!/usr/bin/env python3
"""Frontier exploration for the maze robot.

Needs the sim and nav_slam.launch.py running. Repeatedly finds the edge of the known
map (free cells touching unknown space), sends Nav2 there, and stops when nothing is
left to explore.
    python3 src/maze_robot/scripts/explore.py          # explore, then stop
    python3 src/maze_robot/scripts/explore.py --home   # explore, then drive back to the start
"""
import math
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

CLEARANCE_CELLS = 5      # frontier targets must be this many cells from a wall (0.25 m)
MIN_CLUSTER_CELLS = 8    # ignore tiny frontier specks
VISITED_RADIUS = 0.7     # m: don't pick targets near goals we already tried
MAX_FAILURES = 4         # stop after this many failed goals in a row


class Explorer(Node):
    def __init__(self):
        super().__init__(
            "explorer",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tried = []  # (x, y) of every goal we have sent

    def on_map(self, msg):
        self.map = msg

    def spin_for(self, seconds):
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def find_frontiers(self):
        """Return [(x, y, cluster_size), ...] in map coordinates."""
        m = self.map
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        grid = np.array(m.data, dtype=np.int16).reshape(h, w)  # row 0 = bottom (y = oy)
        free = (grid >= 0) & (grid < 50)
        unknown = grid < 0
        occupied = grid >= 50

        # Free cells with an unknown 4-neighbour
        near_unknown = np.zeros_like(unknown)
        near_unknown[1:, :] |= unknown[:-1, :]
        near_unknown[:-1, :] |= unknown[1:, :]
        near_unknown[:, 1:] |= unknown[:, :-1]
        near_unknown[:, :-1] |= unknown[:, 1:]
        frontier = free & near_unknown

        # Cells too close to a wall make poor targets
        near_wall = np.zeros_like(occupied)
        for dy in range(-CLEARANCE_CELLS, CLEARANCE_CELLS + 1):
            for dx in range(-CLEARANCE_CELLS, CLEARANCE_CELLS + 1):
                near_wall |= np.roll(np.roll(occupied, dy, axis=0), dx, axis=1)
        frontier &= ~near_wall

        # Group touching frontier cells into clusters
        cells = set(map(tuple, np.argwhere(frontier).tolist()))
        clusters = []
        while cells:
            seed = cells.pop()
            stack, cluster = [seed], [seed]
            while stack:
                r, c = stack.pop()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        n = (r + dr, c + dc)
                        if n in cells:
                            cells.remove(n)
                            stack.append(n)
                            cluster.append(n)
            if len(cluster) >= MIN_CLUSTER_CELLS:
                clusters.append(cluster)

        # One target per cluster: the frontier cell closest to the cluster's centre
        targets = []
        for cl in clusters:
            arr = np.array(cl)
            centre = arr.mean(axis=0)
            r, c = cl[int(np.argmin(((arr - centre) ** 2).sum(axis=1)))]
            targets.append((ox + (c + 0.5) * res, oy + (r + 0.5) * res, len(cl)))
        return targets

    def pick_target(self, robot):
        """Nearest frontier we haven't already tried, as (distance, x, y), or None."""
        best = None
        for x, y, _size in self.find_frontiers():
            if any(math.hypot(x - tx, y - ty) < VISITED_RADIUS for tx, ty in self.tried):
                continue
            d = math.hypot(x - robot[0], y - robot[1])
            if best is None or d < best[0]:
                best = (d, x, y)
        return best

    def go(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        send = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        return result.result().status == GoalStatus.STATUS_SUCCEEDED


def main():
    go_home = "--home" in sys.argv
    rclpy.init()
    ex = Explorer()
    log = ex.get_logger()

    log.info("Waiting for Nav2, the map, and the robot's position...")
    ex.nav.wait_for_server()
    while rclpy.ok() and (ex.map is None or ex.robot_xy() is None):
        ex.spin_for(0.5)
    start = ex.robot_xy()
    log.info(f"Start position: ({start[0]:.2f}, {start[1]:.2f})")

    goals_sent, failures, empty_checks = 0, 0, 0
    while rclpy.ok():
        ex.spin_for(3.0)  # give SLAM time to publish the latest map
        robot = ex.robot_xy()
        if robot is None:
            continue
        target = ex.pick_target(robot)
        if target is None:
            empty_checks += 1
            if empty_checks >= 2:  # check twice, in case the map was just lagging
                log.info("No frontiers left: exploration complete.")
                break
            continue
        empty_checks = 0
        dist, x, y = target
        goals_sent += 1
        ex.tried.append((x, y))
        log.info(f"Goal {goals_sent}: frontier at ({x:.2f}, {y:.2f}), {dist:.1f} m away")
        if ex.go(x, y, math.atan2(y - robot[1], x - robot[0])):
            failures = 0
        else:
            failures += 1
            log.warn(f"Goal {goals_sent} failed ({failures}/{MAX_FAILURES} in a row)")
            if failures >= MAX_FAILURES:
                log.error("Too many failures in a row, stopping.")
                break

    if go_home and rclpy.ok():
        log.info("Driving back to the start...")
        ex.go(start[0], start[1], 0.0)
    log.info(f"Finished after {goals_sent} goals. Save the map now, while SLAM is still running.")
    rclpy.shutdown()


if __name__ == "__main__":
    main()