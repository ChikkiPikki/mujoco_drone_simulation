import numpy as np
import mujoco
from mujoco import MjModel, MjData
import cv2

from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Pose, Point, Quaternion
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# QoS for image topic
image_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1
)

class Drone(Node):
    # T = k * w^2
    max_rotor_acc = 100
    k = 2.9389246942039545e-06
    w = np.array([0, 0, 0, 0])

    def __init__(self, id, model: MjModel, data: MjData):
        """
        Initialize the drone object and the ROS node
        Parameters:
            id: used to query velocity, positions, actuators, image etc. pertaining to the particular drone
            model: the mujoco model containing this drone
            data: simulation data from mujoco
        """
        self.name = 'x2_' + str(id)
        self.id = model.body(self.name).id

        super().__init__(self.name)
        print("Started")

        self.model = model
        self.data = data
        self.camera = f'track_{id}'

        print('camera:', self.camera)
        self.cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, self.camera)

        self.img = np.zeros((1080, 1200, 3), dtype=np.uint8)

        self.publisher_image = self.create_publisher(Image, f'drone/{self.name}/image', qos_profile=image_qos)
        self.publisher_pose = self.create_publisher(Pose, f'drone/{self.name}/pose', 0)

        self.subscriber_add_waypoint = self.create_subscription(
            Pose, f'drone/{self.name}/add_waypoint', self._receive_goal_pose, 0)

        self.bridge = CvBridge()

        # All timers run in the default callback group (single-threaded)
        self.create_timer(0.01, self._pose_publish)

        self.waypoints = []
        self.current_heading_waypoint_index = 0
        self.position = np.array([])

        print("Init complete")
        
    def render_and_publish(self, renderer: mujoco.Renderer):
        """
        Render the camera image using a shared renderer and publish it.
        This avoids using per-instance renderer to prevent image data collision.
        """
        renderer.update_scene(self.data, camera=self.camera)
        rgb = renderer.render()
        self.img = cv2.cvtColor(rgb[::-1, :, :], cv2.COLOR_RGB2BGR)

        msg = self.bridge.cv2_to_imgmsg(self.img, encoding='bgr8')
        self.publisher_image.publish(msg)

    def _pose_publish(self):
        """
        Publish the current position and orientation of this drone
        """
        pose = Pose()
        pose.position = Point(
            x=self.data.xpos[self.id][0],
            y=self.data.xpos[self.id][1],
            z=self.data.xpos[self.id][2]
        )

        pose.orientation = Quaternion(
            x=self.data.xquat[self.id][0],
            y=self.data.xquat[self.id][1],
            z=self.data.xquat[self.id][2],
            w=self.data.xquat[self.id][3]
        )

        self.publisher_pose.publish(pose)

    def _PD_controller(self):
        """
        The PD controller of the drone that continuously runs to ensure
        the drone follows the waypoint headings
        """
        # Accessing waypoints directly is now safe due to single-threaded design
        if self.waypoints:
            goal_pose = self.waypoints[self.current_heading_waypoint_index]
            # Implement control logic here
            pass

    def _receive_goal_pose(self, pose: Pose):
        """
        Receive the goal pose of the waypoint and append it safely to the list.
        """
        self.waypoints.append(pose)
