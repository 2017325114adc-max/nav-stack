import csv
from math import ceil, floor, hypot
from pathlib import Path as FilePath
import subprocess
import sys
from time import perf_counter

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.ndimage import distance_transform_edt


def pose(x, y):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.w = 1.0
    return p


def main(mode):
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    nav = BasicNavigator()
    start, goal = pose(-2.0, -0.5), pose(2.0, -0.5)
    nav.setInitialPose(start)
    nav.waitUntilNav2Active()

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps = []
    nav.create_subscription(OccupancyGrid, "/map", maps.append, qos)
    until = perf_counter() + 10
    while not maps and perf_counter() < until:
        rclpy.spin_once(nav, timeout_sec=0.2)
    if not maps:
        raise RuntimeError("收不到固定地图 /map")

    info = maps[0].info
    w, h, res = info.width, info.height, info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y

    def cell(x, y):
        return floor((x - ox) / res), floor((y - oy) / res)

    grid = np.asarray(maps[0].data).reshape(h, w)
    distance = distance_transform_edt(grid < 65)
    clearance = distance * res

    if mode == "mine":
        sx, sy = cell(start.pose.position.x, start.pose.position.y)
        gx, gy = cell(goal.pose.position.x, goal.pose.position.y)
        free = (grid >= 0) & (clearance > 0.22)
        rows = ["".join("." if v else "#" for v in row) for row in free]
        payload = (f"{w} {h} {sx} {sy} {gx} {gy}\n"
                   + "\n".join(rows) + "\n"
                   + " ".join(map(str, distance.flat)))

    begin = perf_counter()
    if mode == "mine":
        output = subprocess.check_output(
            ["/tmp/w8_d6_astar", "plan"], input=payload, text=True)
        path = Path()
        for token in output.split():
            row, col = divmod(int(token), w)
            path.poses.append(pose(ox + (col + 0.5) * res,
                                   oy + (row + 0.5) * res))
    else:
        plan = nav._getPathImpl(start, goal, planner_id="GridBased", use_start=True)
        path = plan.path if plan is not None else Path()
    planning_ms = (perf_counter() - begin) * 1000

    status, length, gap = "NO_PATH", "", ""
    arrived = False

    if len(path.poses) >= 2:
        end = path.poses[-1].pose.position
        if hypot(end.x - goal.pose.position.x, end.y - goal.pose.position.y) > res:
            status = "GOAL_MISMATCH"
        else:
            path.poses[0], path.poses[-1] = start, goal
            path.header.frame_id = "map"
            path.header.stamp = nav.get_clock().now().to_msg()
            for p in path.poses:
                p.header = path.header

            length, gap = 0.0, float("inf")
            points = [p.pose.position for p in path.poses]
            for a, b in zip(points, points[1:]):
                step = hypot(b.x - a.x, b.y - a.y)
                length += step
                samples = max(2, ceil(2 * step / res) + 1)
                for x, y in np.linspace((a.x, a.y), (b.x, b.y), samples):
                    col, row = cell(x, y)
                    d = clearance[row, col] if 0 <= col < w and 0 <= row < h else 0.0
                    gap = min(gap, d)

            pub = nav.create_publisher(Path, "/w8_d6_path", qos)
            pub.publish(path)
            status = "NOT_RUN"
            if input("在 RViz 看完路径，输入 y 开始跟踪：").strip().lower() == "y":
                if nav.followPath(path, controller_id="FollowPath",
                                  goal_checker_id="general_goal_checker"):
                    while not nav.isTaskComplete():
                        pass
                    result = nav.getResult()
                    status, arrived = result.name, result == TaskResult.SUCCEEDED
                else:
                    status = "REJECTED"

    file = FilePath("data/w8_d6/compare.csv")
    new_file = not file.exists() or file.stat().st_size == 0
    row = [mode, length, round(planning_ms, 3), gap, status, int(arrived)]
    with file.open("a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["planner", "length_m", "planning_ms",
                             "clearance_m", "controller_result", "arrived"])
        writer.writerow(row)
    print(row)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in ("dijkstra", "astar", "mine"):
        raise SystemExit("用法：compare_d6.py dijkstra|astar|mine")
    main(sys.argv[1])