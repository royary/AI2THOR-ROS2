from typing import Optional
import ai2thor
import ai2thor.controller
import rclpy
from rclpy.node import Node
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

def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = Ai2ThorBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        print("hi")
        rclpy.shutdown()