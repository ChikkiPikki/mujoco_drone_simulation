import time
import mujoco
import mujoco.viewer
import cv2
from mujoco_drone_simulation.Drone import Drone
from threading import Thread, Lock
import numpy as np
from ament_index_python.packages import get_package_share_directory
import os
import rclpy
from rclpy.executors import MultiThreadedExecutor

rclpy.init(args=None)


# Get absolute path to scene.xml inside installed package
scene_path = os.path.join(
    get_package_share_directory('mujoco_drone_simulation'),
    'assets',
    'scene.xml'
)

model = mujoco.MjModel.from_xml_path(scene_path)
data = mujoco.MjData(model)

executor = MultiThreadedExecutor()

drone_count = 4
Drones = []
for i in range(0, drone_count):
    node = Drone(i, model, data)
    Drones.append(node)
    executor.add_node(node)

executor_thread = Thread(target=executor.spin, daemon=True)
executor_thread.start()

img_lock = Lock()  # Lock for accessing shared images safely



def main():
    renderer = mujoco.Renderer(model, width=160, height=120)
    # Main thread: Viewer + GUI
    
    with mujoco.viewer.launch_passive(model, data) as viewer:
        print("Viewer running. Press ESC to quit.")

        while viewer.is_running():
            for drone in Drones:
                drone.render_and_publish(renderer)
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.001)

if __name__=='__main__':

    main()