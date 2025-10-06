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
from sensor_msgs.msg import CameraInfo
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_msgs.msg import String


def compute_custom_observation(event):
    pos = event.metadata["agent"]["position"]
    x, y, z = pos["x"], pos["y"], pos["z"]
    temperature = 4 * x + 7 * y + 10 * z
    air_velocity = 2 * x + 2 * y + 10 * z
    return temperature, air_velocity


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

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._broadcast_static_camera_tf()
        self.cam_info_pub = self.create_publisher(CameraInfo, "ai2thor/camera_info", 10)

        self.sensor_pub = self.create_publisher(
            DiagnosticArray, "ai2thor/custom_sensors", 10
        )
        self.create_timer(0.5, self.publish_custom_sensors)  # 2 Hz update

        self.command_sub = self.create_subscription(
            String,
            "ai2thor/command",
            self.handle_command,
            10
        )

    def publish_custom_sensors(self) -> None:
        event = self.controller.step(action="Pass")
        temperature, air_velocity = compute_custom_observation(event)

        array_msg = DiagnosticArray()
        array_msg.header.stamp = self.get_clock().now().to_msg()

        status = DiagnosticStatus()
        status.level = DiagnosticStatus.OK
        status.name = "ai2thor/custom_sensors"
        status.message = ""

        status.values.append(KeyValue(key="temperature",
                                    value=f"{temperature:.3f}"))
        status.values.append(KeyValue(key="air_velocity",
                                    value=f"{air_velocity:.3f}"))

        array_msg.status.append(status)
        self.sensor_pub.publish(array_msg)

    def handle_command(self, msg: String) -> None:
        result = self.controller.step(action=msg.data)
        success = result.metadata.get("lastActionSuccess", True)
        pos = result.metadata["agent"]["position"]
        self.get_logger().info(f"{msg.data}: success={success}, pos={pos}")

        # try:
        #     result = self.controller.step(action=msg.data)
        #     if not result.metadata.get("lastActionSuccess", True):
        #         self.get_logger().warn(f"Action {msg.data} failed")
        # except Exception as exc:
        #     self.get_logger().error(f"Step {msg.data} raised: {exc}")

        
    def _make_camera_info(self) -> CameraInfo:
        info = CameraInfo()
        info.header.frame_id = "camera_link"
        info.width = 640
        info.height = 480
        fx = fy = 0.5 * info.width / math.tan(math.radians(90) / 2.0)
        cx = info.width / 2.0
        cy = info.height / 2.0
        info.k = [fx, 0.0, cx,
                0.0, fy, cy,
                0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0,
                0.0, fy, cy, 0.0,
                0.0, 0.0, 1.0, 0.0]
        return info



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

        transform = TransformStamped()
        transform.header.stamp = pose.header.stamp
        transform.header.frame_id = "map"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = pose.pose.position.x
        transform.transform.translation.y = pose.pose.position.y
        transform.transform.translation.z = pose.pose.position.z
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)


    def _broadcast_static_camera_tf(self) -> None:
        static_tf = TransformStamped()
        static_tf.header.stamp = self.get_clock().now().to_msg()
        static_tf.header.frame_id = "base_link"
        static_tf.child_frame_id = "camera_link"
        static_tf.transform.translation.x = 0.0  # offset from agent; tweak to match camera pose
        static_tf.transform.translation.y = 0.0
        static_tf.transform.translation.z = 1.6
        static_tf.transform.rotation.x = 0.0
        static_tf.transform.rotation.y = 0.0
        static_tf.transform.rotation.z = 0.0
        static_tf.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(static_tf)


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
        grid.info.origin.orientation.x = 0.0
        grid.info.origin.orientation.y = 0.0
        grid.info.origin.orientation.z = 0.0
        grid.info.origin.orientation.w = 1.0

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
        msg.header.frame_id = "camera_link"
        now = self.get_clock().now().to_msg()
        msg.header.stamp = now

        info = self._make_camera_info()
        info.header.stamp = now

        self.rgb_pub.publish(msg)
        self.cam_info_pub.publish(info)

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
