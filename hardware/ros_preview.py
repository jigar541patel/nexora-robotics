"""Sensor-only ROS 2 preview. Never publishes motor commands."""
import math
import cv2
import numpy as np

from core.navigation import Navigator, N, SCALE, CENTER
from vision.crates import annotate


def scan_arrays(msg):
    d = np.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min + np.arange(len(d))*msg.angle_increment
    valid = np.isfinite(d) & (d >= msg.range_min) & (d <= msg.range_max)
    return angles[valid], d[valid]


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import LaserScan, CompressedImage
    from nav_msgs.msg import Odometry, OccupancyGrid
    from geometry_msgs.msg import PoseStamped

    rclpy.init()
    node = rclpy.create_node('nexora_preview')
    nav = Navigator()
    maps = node.create_publisher(OccupancyGrid, 'nexora/map', 1)
    images = node.create_publisher(CompressedImage, 'nexora/marked/compressed', 1)
    last = None

    def odometry(msg):
        nonlocal last
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        x, y = pose.position.x, pose.position.y
        if last is not None:
            a, b, heading = last
            rotation = math.remainder(yaw-heading, math.tau)
            mid = heading + rotation/2
            nav.predict((x-a)*math.cos(mid)+(y-b)*math.sin(mid), rotation)
        last = x, y, yaw

    def goal(msg):
        if msg.header.frame_id == 'nexora_start':
            nav.target((msg.pose.position.x, msg.pose.position.y))

    def scan(msg):
        angles, d = scan_arrays(msg)
        if last is None or len(d) < 12:
            return
        nav.observe(angles, d, msg.range_max)
        grid = OccupancyGrid()
        grid.header.stamp = msg.header.stamp
        grid.header.frame_id = 'nexora_start'
        grid.info.resolution = 1/SCALE
        grid.info.width = grid.info.height = N
        grid.info.origin.position.x = grid.info.origin.position.y = -(CENTER+.5)/SCALE
        grid.info.origin.orientation.w = 1.
        grid.data = np.where(nav.grid>=2,100,np.where(nav.grid<0,0,-1)).ravel().tolist()
        maps.publish(grid)
        if nav.goal is not None:
            v, w = nav.command(angles, d)
            node.get_logger().info(f'Preview only {nav.status} {v:.2f} m/s {w:.2f} rad/s')

    def image(msg):
        bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return
        marked, _ = annotate(bgr[:,:,::-1])
        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = cv2.imencode('.jpg', marked[:,:,::-1])[1].tobytes()
        images.publish(out)

    node.create_subscription(Odometry, 'odom', odometry, qos)
    node.create_subscription(LaserScan, 'scan', scan, qos)
    node.create_subscription(PoseStamped, 'goal_pose', goal, 1)
    node.create_subscription(CompressedImage, 'camera/image_raw/compressed', image, qos)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
