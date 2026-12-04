#!/usr/bin/env python3
"""
ROS 2 Node for 5R Planar Closed-Chain Robot Inverse Kinematics & Trajectory Generation.

Subscribes:
  - /target_position (geometry_msgs/msg/Point): Target (x, y) coordinates of the end-effector in meters.

Publishes:
  - /joint_states (sensor_msgs/msg/JointState): Current interpolated joint angles [qA, qB] (rad).
  - /stepper_commands (std_msgs/msg/Int32MultiArray): Target stepper motor step counts [stepA, stepB].
  - /sim_joint_commands (std_msgs/msg/Float64MultiArray): Commanded angles for simulation / MuJoCo bridge.

References:
  - Analytical 5-bar IK geometry: Bench Robotics (https://benchrobotics.com/arduino/five-bar-parallel-mechanism-planar-robot-arm/)
  - Trapezoidal velocity profile: Lynch & Park, Modern Robotics (https://hades.mech.northwestern.edu/images/7/7f/MR.pdf)
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32MultiArray


class FiveRIkNode(Node):
    def __init__(self):
        super().__init__('five_r_ik_node')

        # --- Mechanism Parameters (meters) ---
        self.declare_parameter('l0', 0.020)   # Half-distance between base motor axes (50 mm)
        self.declare_parameter('l1', 0.100)   # Active link length (100 mm)
        self.declare_parameter('l2', 0.185)   # Passive link length (185 mm)

        # --- Stepper Motor Parameters ---
        self.declare_parameter('steps_per_rev', 200)    # Standard NEMA 17 (1.8 deg/step)
        self.declare_parameter('microstepping', 16)     # TB6600 driver microstepping (1, 2, 4, 8, 16, 32)

        # --- Trajectory Parameters ---
        #self.declare_parameter('t0', 1.0)     # Accel/decel duration (seconds)
        #self.declare_parameter('t1', 1.0)     # Cruise duration (seconds)
        #self.declare_parameter('timer_period', 0.02)  # 50 Hz control loop (0.02 s)

        self.declare_parameter('t0', 0.25)     # Accel/decel: 0.25 s
        self.declare_parameter('t1', 0.30)     # Cruise: 0.30 s
        self.declare_parameter('timer_period', 0.02)  # 50 Hz control loop    
        # Retrieve parameters
        self.l0 = self.get_parameter('l0').value
        self.l1 = self.get_parameter('l1').value
        self.l2 = self.get_parameter('l2').value
        self.steps_per_rev = self.get_parameter('steps_per_rev').value
        self.microstepping = self.get_parameter('microstepping').value
        self.total_steps_per_rev = self.steps_per_rev * self.microstepping

        self.t0 = self.get_parameter('t0').value
        self.t1 = self.get_parameter('t1').value
        self.timer_period = self.get_parameter('timer_period').value

        # --- State Variables ---
        self.current_qA = 0.0
        self.current_qB = 0.0
        self.target_qA = 0.0
        self.target_qB = 0.0
        self.start_qA = 0.0
        self.start_qB = 0.0

        self.is_moving = False
        self.traj_time = 0.0
        self.traj_total_time = 2 * self.t0 + self.t1

        # --- Publishers & Subscribers ---
        self.target_sub = self.create_subscription(
            Point,
            '/target_position',
            self.target_callback,
            10
        )

        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.sim_cmd_pub = self.create_publisher(Float64MultiArray, '/sim_joint_commands', 10)
        self.stepper_cmd_pub = self.create_publisher(Int32MultiArray, '/stepper_commands', 10)

        # Control loop timer
        self.timer = self.create_timer(self.timer_period, self.control_loop)

        self.get_logger().info("5R Planar IK Node initialized successfully.")
        self.get_logger().info(f"Link lengths: l0={self.l0}m, l1={self.l1}m, l2={self.l2}m")
        self.get_logger().info("Publish a target using: ros2 topic pub /target_position geometry_msgs/msg/Point \"{x: 0.0, y: -0.25}\" -1")

    def solve_ik(self, x, y):
        """Solves analytical IK for the 5R planar closed chain mechanism."""
        # Arm extends in the negative Y direction
        if y > 0:
            y = -y

        d1 = math.hypot(x + self.l0, y)
        d2 = math.hypot(x - self.l0, y)

        reach_max = self.l1 + self.l2
        reach_min = abs(self.l1 - self.l2)

        # Check reachable workspace
        if d1 > reach_max or d1 < reach_min or d2 > reach_max or d2 < reach_min:
            self.get_logger().warn(f"Target ({x:.3f}, {y:.3f}) is outside reachable workspace! d1={d1:.3f}, d2={d2:.3f}")
            return None, None

        # Law of Cosines
        cos_alpha1 = (self.l1**2 + d1**2 - self.l2**2) / (2 * self.l1 * d1)
        cos_alpha2 = (self.l1**2 + d2**2 - self.l2**2) / (2 * self.l1 * d2)

        # Clamp for float precision stability
        cos_alpha1 = max(-1.0, min(1.0, cos_alpha1))
        cos_alpha2 = max(-1.0, min(1.0, cos_alpha2))

        alpha1 = math.acos(cos_alpha1)
        alpha2 = math.acos(cos_alpha2)

        phi1 = math.atan2(y, x + self.l0)
        phi2 = math.atan2(y, x - self.l0)

        qA = math.pi - phi1 + alpha1
        qB = -phi2 - alpha2

        # Wrap to [-pi, pi]
        qA = (qA + math.pi) % (2 * math.pi) - math.pi
        qB = (qB + math.pi) % (2 * math.pi) - math.pi

        return qA, qB

    def trapezoidal_profile(self, q0, q1, t, t0, t1):
        """Trapezoidal velocity profile calculation."""
        T = 2 * t0 + t1
        if t <= 0:
            return q0
        if t >= T:
            return q1

        max_vel = (q1 - q0) / (t0 + t1)
        acc = max_vel / t0

        if t <= t0:
            return q0 + 0.5 * acc * (t**2)
        elif t <= t0 + t1:
            return q0 + 0.5 * acc * (t0**2) + max_vel * (t - t0)
        else:
            return q1 - 0.5 * acc * ((T - t)**2)

    def rad_to_steps(self, angle_rad):
        """Converts radians to integer stepper motor steps."""
        return int(round((angle_rad / (2 * math.pi)) * self.total_steps_per_rev))

    def target_callback(self, msg: Point):
        """Callback when a new Cartesian (x, y) target arrives."""
        qA, qB = self.solve_ik(msg.x, msg.y)
        if qA is None or qB is None:
            return

        self.start_qA = self.current_qA
        self.start_qB = self.current_qB
        self.target_qA = qA
        self.target_qB = qB

        self.traj_time = 0.0
        self.is_moving = True
        self.get_logger().info(f"New Target: ({msg.x:.3f}, {msg.y:.3f}) -> qA: {qA:.3f} rad ({math.degrees(qA):.1f} deg), qB: {qB:.3f} rad ({math.degrees(qB):.1f} deg)")

    def control_loop(self):
        """Periodic control loop at 50 Hz."""
        if self.is_moving:
            self.traj_time += self.timer_period
            if self.traj_time >= self.traj_total_time:
                self.current_qA = self.target_qA
                self.current_qB = self.target_qB
                self.is_moving = False
                self.get_logger().info("Target position reached.")
            else:
                self.current_qA = self.trapezoidal_profile(
                    self.start_qA, self.target_qA, self.traj_time, self.t0, self.t1
                )
                self.current_qB = self.trapezoidal_profile(
                    self.start_qB, self.target_qB, self.traj_time, self.t0, self.t1
                )

        now = self.get_clock().now().to_msg()

        # 1. Publish JointState (standard ROS 2 format)
        joint_state = JointState()
        joint_state.header.stamp = now
        joint_state.name = ['joint_actA', 'joint_actB']
        joint_state.position = [self.current_qA, self.current_qB]
        self.joint_state_pub.publish(joint_state)

        # 2. Publish Sim Commands (Float64MultiArray for MuJoCo bridge)
        sim_msg = Float64MultiArray()
        sim_msg.data = [self.current_qA, self.current_qB]
        self.sim_cmd_pub.publish(sim_msg)

        # 3. Publish Stepper Steps (for Arduino / Hardware micro-ROS or serial bridge)
        step_msg = Int32MultiArray()
        step_msg.data = [
            self.rad_to_steps(self.current_qA),
            self.rad_to_steps(self.current_qB)
        ]
        self.stepper_cmd_pub.publish(step_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FiveRIkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
