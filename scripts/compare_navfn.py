import csv
import sys
from math import hypot
from time import perf_counter

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def pose(x, y):
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.orientation.w = 1.0
    return msg


mode = sys.argv[1]
rclpy.init(args=[])
nav = BasicNavigator()
start, goal = pose(-2.0, -0.5), pose(2.0, -0.5)
nav.setInitialPose(start)
nav.waitUntilNav2Active()

plan = nav._getPathImpl(start, goal, planner_id="GridBased", use_start=True)
if plan is None or not plan.path.poses:
    raise SystemExit("规划失败，未到达")

points = [(p.pose.position.x, p.pose.position.y) for p in plan.path.poses]
length = sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
with open(f"{mode}_path.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["x_m", "y_m"])
    writer.writerows(points)

planning_ms = plan.planning_time.sec * 1000 + plan.planning_time.nanosec / 1e6
started = perf_counter()
if not nav.followPath(plan.path):
    raise SystemExit("控制器拒绝路径，未到达")
while not nav.isTaskComplete():
    pass

arrived = nav.getResult() == TaskResult.SUCCEEDED
arrival_s = f"{perf_counter() - started:.2f}" if arrived else "-"
print(f"| {mode} | {length:.3f} | {planning_ms:.3f} | {'是' if arrived else '否'} | {arrival_s} |")
nav.destroy_node()
rclpy.shutdown()