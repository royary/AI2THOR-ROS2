from typing import Optional
import math
import ai2thor
import ai2thor.controller
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler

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
        self.pose_pub = self.create_publisher(PoseStamped, "ai2thor/pose", 10)
        self.create_timer(0.1, self.publish_pose)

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

def main(args: Optional[list] = None) -> None:
    print("hi")
    rclpy.init(args=args)
    node = Ai2ThorBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":   # ← this actually invokes main()
    main()