from math import ceil, hypot
from sys import argv
from time import perf_counter

ROBOT_RADIUS = 0.22
RADII = (0.15, 0.30, 0.50)


def inflate(data, width, height, resolution, radius):
    reach = ceil(max(ROBOT_RADIUS, radius) / resolution)
    offsets = []
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            distance = hypot(dx, dy) * resolution
            if distance <= ROBOT_RADIUS:
                value = 100
            elif distance < radius:
                value = ceil(99 * (radius - distance) / (radius - ROBOT_RADIUS))
            else:
                continue
            offsets.append((dx, dy, value))

    cost = list(data)
    for index, occupancy in enumerate(data):
        if occupancy != 100:
            continue
        y, x = divmod(index, width)
        for dx, dy, value in offsets:
            col, row = x + dx, y + dy
            if 0 <= col < width and 0 <= row < height:
                cell = row * width + col
                if cost[cell] >= 0:
                    cost[cell] = max(cost[cell], value)
    return cost


def passage_width(values, resolution):
    longest = run = 0
    for value in values:
        run = run + 1 if 0 <= value < 100 else 0
        longest = max(longest, run)
    return longest * resolution


def main():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile

    if len(argv) != 5 or argv[1] not in ("row", "col"):
        raise SystemExit("用法：inflate_map.py row|col 固定编号 起始编号 结束编号")
    axis = argv[1]
    line, first, last = map(int, argv[2:])

    rclpy.init(args=[])
    node = rclpy.create_node("w8_inflate")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = [
        node.create_publisher(OccupancyGrid, f"/w8_costmap_{round(r * 100)}", qos)
        for r in RADII
    ]
    done = False

    def on_map(msg):
        nonlocal done
        if done or 100 not in msg.data:
            return
        done = True
        width, height = msg.info.width, msg.info.height
        resolution = msg.info.resolution
        lines, length = (height, width) if axis == "row" else (width, height)
        if not (0 <= line < lines and 0 <= first <= last < length):
            raise ValueError("通道截线的编号超出地图范围")

        if axis == "row":
            cut = [line * width + x for x in range(first, last + 1)]
        else:
            cut = [y * width + line for y in range(first, last + 1)]

        print("| 膨胀半径 (m) | 计算耗时 (ms) | 通行宽度 (m) |")
        print("|---:|---:|---:|")
        for radius, pub in zip(RADII, pubs):
            started = perf_counter()
            cost = inflate(msg.data, width, height, resolution, radius)
            elapsed = (perf_counter() - started) * 1000
            passage = passage_width((cost[i] for i in cut), resolution)

            result = OccupancyGrid()
            result.header = msg.header
            result.info = msg.info
            result.data = cost
            pub.publish(result)
            print(f"| {radius:.2f} | {elapsed:.2f} | {passage:.2f} |")

    node.create_subscription(OccupancyGrid, "/w8_grid_map", on_map, qos)
    rclpy.spin(node)


if __name__ == "__main__":
    main()