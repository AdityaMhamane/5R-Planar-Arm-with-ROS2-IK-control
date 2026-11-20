#!/usr/bin/env python3
"""
MuJoCo Simulation Node synced with ROS 2.
Subscribes to /sim_joint_commands or /joint_states and mirrors the motion in MuJoCo viewer.
"""

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import mujoco
import mujoco.viewer


class MujocoRosNode(Node):
    def __init__(self, model, data):
        super().__init__('mujoco_ros_sim')
        self.model = model
        self.data = data
        self.cmd_sub = self.create_subscription(
            Float64MultiArray,
            '/sim_joint_commands',
            self.command_callback,
            10
        )
        self.get_logger().info("MuJoCo ROS 2 Simulation Node initialized.")

    def command_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 2:
            self.data.ctrl[0] = msg.data[0]
            self.data.ctrl[1] = msg.data[1]


def main(args=None):
    rclpy.init(args=args)

    model = mujoco.MjModel.from_xml_path('5BarPlanar.xml')
    data = mujoco.MjData(model)

    ros_node = MujocoRosNode(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running() and rclpy.ok():
            step_start = time.time()

            rclpy.spin_once(ros_node, timeout_sec=0.001)
            mujoco.mj_step(model, data)
            viewer.sync()

            time_until_next = model.opt.timestep - (time.time() - step_start)
            if time_until_next > 0:
                time.sleep(time_until_next)

    ros_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
