from typing import Optional
import math
import numpy as np
import ai2thor
import ai2thor.controller
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class Ai2ThorBridge(Node):
    def __init__(self) -> None:
        super().__init__('ai2thor_bridge')

        self.controller = ai2thor.controller.Controller(
            width = 640,
            height = 480,
            fieldOfView = 90,
            agenMode = "default",
            scene = "FloorPlan1",
        )

        event = self.controller.step(action="Pass")
        if not event.third_party_camera_frames:
            self.controller.step(
                action="AddThirdPartyCamera",
                position={"x": 0.0, "y": 1.6, "z": 0.0},
                rotation={"x": 35.0, "y": 0.0, "z": 0.0},
                fieldOfView=90.0,
            )

        self.pose_pub = self.create_publisher(PoseStamped, "ai2thor/pose", 10)
        self.create_timer(0.1, self.publish_pose)

        self.map_pub = self.create_publisher(OccupancyGrid, "ai2thor/map", 10)
        self.create_timer(1.0, self.publish_map)

        self.bridge = CvBridge()
        self.rgb_pub = self.create_publisher(Image, "ai2thor/rgb_thirdperson", 10)
        self.create_timer(0.1, self.publish_rgb)  # ~10 Hz; adjust for your needs


    def publish_pose(self) -> None:
        event = self.controller.step(action="Pass")
        agent = event.metadata["agent"]

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"

        pose.pose.position.x = agent["position"]["z"]
        pose.pose.position.y = agent["position"]["x"]
        pose.pose.position.z = agent["position"]["y"]

        roll = -math.radians(agent["rotation"]["z"])
        pitch = -math.radians(agent["rotation"]["x"])
        yaw = math.radians(agent["rotation"]["y"])
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        self.pose_pub.publish(pose)

    def publish_map(self) -> None:
        event = self.controller.step(action="GetReachablePositions", gridSize=0.25)
        positions = event.metadata["reachablePositions"]

        resolution = 0.25
        half_extent = 25.0
        width = height = int((2 * half_extent) / resolution)

        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = "map"
        grid.info.resolution = resolution
        grid.info.width = width
        grid.info.height = height
        grid.info.origin.position.x = -half_extent
        grid.info.origin.position.y = 0.0
        grid.info.origin.position.z = -half_extent

        data = np.full((height, width), -1, dtype=np.int8)    # -1 = unknown
        for pos in positions:
            u = int((pos["z"] + half_extent) / resolution)    # Unity Z → ROS X
            v = int((pos["x"] + half_extent) / resolution)    # Unity X → ROS Y
            if 0 <= u < width and 0 <= v < height:
                data[v, u] = 0                                # 0 = free space

        grid.data = data.flatten().tolist()
        self.map_pub.publish(grid)

    def publish_rgb(self) -> None:
        event = self.controller.step(action="Pass")
        if not event.third_party_camera_frames:
            return  # camera missing; bail out

        frame = event.third_party_camera_frames[0]  # numpy array, shape (H, W, 3)
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="rgb8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_link"
        self.rgb_pub.publish(msg)


def main(args: Optional[list] = None) -> None:
    print("hi")
    rclpy.init(args=args)
    node = Ai2ThorBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":   
    main()