#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import time
import threading
import sys
import os
import time

import rclpy

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration 
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import Int32, Bool, Float32MultiArray, Int16MultiArray, String, Empty
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from delto_utility import delto_modbus_TCP as delto_TCP



class DeltoROSDriver(Node):

    def __init__(self):

        # ROS2 Node Initialize
        super().__init__('delto_3f_driver')
        qos_profile = QoSProfile(
            depth=2,
            reliability=QoSReliabilityPolicy.RELIABLE
        )

        fast_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            depth=1,
            lifespan=Duration(seconds=1),
            history=QoSHistoryPolicy.KEEP_LAST)
        
        self.declare_parameter('ip', "169.254.186.72")
        self.declare_parameter('port', 10000)
        self.declare_parameter('slaveID', 1)
        self.declare_parameter('dummy', False)

        self.joint_state_list = [0.0]*12
        self.current_joint_state = [0.0]*12
        self.target_joint_state = [0.0]*12
        self.fixed_joint_state = [0]*12
        self.electric_current = [0]*12  # Motor electric current
        self.product_id = 0
        self.firmware_version = 0

        self.joint_state_feedback = JointTrajectoryPoint()
        self.vel = []
        self.delto_client = delto_TCP.Communication()
        self.stop_thread = False
        self.lock = threading.Lock()
        self.is_connected = False
        
        # Too high frequency will cause blocking sub/pub
        self.publish_rate = 100
        print('publish late : '+str(self.publish_rate))
        
        
        self.is_dummy = False  # bool(self.get_parameter('dummy').value)
        self.is_connected = False
        # Action Server
        self.jcm_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'delto_controller/follow_joint_trajectory',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )

        self.joint_state_pub = self.create_publisher(
            JointState, 'gripper/joint_states', fast_qos)
        self.grasp_sub = self.create_subscription(
            Bool, 'gripper/grasp', callback=self.grasp_callback, qos_profile=qos_profile)
        self.write_register_sub = self.create_subscription(
            Int16MultiArray, 'gripper/write_register', self.write_register_callback, qos_profile=qos_profile)
        self.grasp_mode_sub = self.create_subscription(
            Int32, 'gripper/grasp_mode', callback=self.grasp_mode_callback, qos_profile=qos_profile)
        self.target_joint_sub = self.create_subscription(
            Float32MultiArray, 'gripper/target_joint', callback=self.target_joint_callback, qos_profile=qos_profile)

        self.joint_state_timer = self.create_timer(
            1/self.publish_rate, self.timer_callback)
        self.read_data_timer = self.create_timer(
            1/self.publish_rate, self.read_all_data_callback)
        self.fixed_joint_sub = self.create_subscription(
            Int16MultiArray, 'gripper/fixed_joint', self.fixed_joint_callback, qos_profile=qos_profile)
        self.set_gain_sub = self.create_subscription(
            Int16MultiArray, 'gripper/request/gain', self.set_gain_callback, qos_profile=qos_profile)
        self.gain_pub = self.create_publisher(
            Int16MultiArray, 'gripper/response/gain', qos_profile=qos_profile)
        
        # Electric current publisher
        self.electric_current_pub = self.create_publisher(
            Int16MultiArray, 'gripper/electric_current', qos_profile=qos_profile)
        
        self.load_pose_sub = self.create_subscription(
            Int32, 'gripper/load_pose', self.load_pose_callback, qos_profile=qos_profile)
        self.save_current_pose_sub = self.create_subscription(
            Int32, 'gripper/save_current_pose', self.save_current_pose_callback, qos_profile=qos_profile)
        self.save_target_pose_sub = self.create_subscription(
            Int32, 'gripper/save_target_pose', self.save_target_pose_callback, qos_profile=qos_profile)
        
        # Force publishers (disabled - HIGH_FORCE/LOW_FORCE registers not defined in enum)
        # self.high_force_pub = self.create_publisher(
        #     Int32, 'gripper/high_force', qos_profile=qos_profile)
        # self.low_force_pub = self.create_publisher(
        #     Int32, 'gripper/low_force', qos_profile=qos_profile)
        # self.force_timer = self.create_timer(
        #     1/self.publish_rate, self.force_publish_callback)
        
        # Coil control subscriptions
        self.set_free_sub = self.create_subscription(
            Bool, 'gripper/set_free', self.set_free_callback, qos_profile=qos_profile)
        self.rom_write_sub = self.create_subscription(
            Bool, 'gripper/rom_write', self.rom_write_callback, qos_profile=qos_profile)
        self.moving_avg_filter_sub = self.create_subscription(
            Bool, 'gripper/moving_average_filter', self.moving_avg_filter_callback, qos_profile=qos_profile)
        
        # Grasp mode request/response
        self.get_grasp_mode_sub = self.create_subscription(
            Empty, 'gripper/request/grasp_mode', self.get_grasp_mode_callback, qos_profile=qos_profile)
        self.grasp_mode_pub = self.create_publisher(
            Int32, 'gripper/response/grasp_mode', qos_profile=qos_profile)
        
        # Network settings subscriptions
        self.set_ip_sub = self.create_subscription(
            String, 'gripper/set_ip', self.set_ip_callback, qos_profile=qos_profile)
        self.set_subnet_mask_sub = self.create_subscription(
            String, 'gripper/set_subnet_mask', self.set_subnet_mask_callback, qos_profile=qos_profile)
        self.set_gateway_sub = self.create_subscription(
            String, 'gripper/set_gateway', self.set_gateway_callback, qos_profile=qos_profile)
        
        # Motion step subscription
        self.set_step_sub = self.create_subscription(
            Int32, 'gripper/set_step', self.set_step_callback, qos_profile=qos_profile)
        
        # Grasp torque subscription
        self.set_grasp_torque_sub = self.create_subscription(
            Int32, 'gripper/set_grasp_torque', self.set_grasp_torque_callback, qos_profile=qos_profile)
        
        # IO torque subscriptions
        self.set_io_low_torque_sub = self.create_subscription(
            Int32, 'gripper/set_io_low_torque', self.set_io_low_torque_callback, qos_profile=qos_profile)
        self.set_io_high_torque_sub = self.create_subscription(
            Int32, 'gripper/set_io_high_torque', self.set_io_high_torque_callback, qos_profile=qos_profile)
        
        # Generic coil control subscription
        # Int16MultiArray: [address, value(0 or 1)]
        self.set_coil_sub = self.create_subscription(
            Int16MultiArray, 'gripper/set_coil', self.set_coil_callback, qos_profile=qos_profile)

        self.reconnect_timer = self.create_timer(1.0, self.reconnect_callback)
        self.reconnect_attempts = 0
        self.max_reconnect_attempts = 100
    
    def load_pose_callback(self, msg):
        """Load saved pose and move gripper to that position (1-30)"""
        if msg.data < 1 or msg.data > 30:
            self.get_logger().error("pose index out of range (1-30)")
            return
            
        try:
            self.delto_client.load_pose(msg.data)
            self.get_logger().info(f"Load pose {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to load pose: {e}")
            self.is_connected = False
        
    def save_current_pose_callback(self, msg):
        """Save current gripper position to specified index (1-30)"""
        if msg.data < 1 or msg.data > 30:
            self.get_logger().error("pose index out of range (1-30)")
            return
        
        try:
            self.delto_client.save_current_pose(msg.data)
            self.get_logger().info(f"Save current pose to {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to save current pose: {e}")
            self.is_connected = False
    
    def save_target_pose_callback(self, msg):
        """Save target position to specified index (1-30)"""
        if msg.data < 1 or msg.data > 30:
            self.get_logger().error("pose index out of range (1-30)")
            return
        
        try:
            self.delto_client.save_target_pose(msg.data)
            self.get_logger().info(f"Save target pose to {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to save target pose: {e}")
            self.is_connected = False
    
    # ==================== Data Read Callback ====================
    def read_all_data_callback(self):
        """Read all input registers at once and store in variables"""
        if self.reconnect_attempts > 1:
            return
        
        if not self.is_connected:
            return
        
        try:
            data = self.delto_client.get_all_input_registers()
            
            # Store position data (convert degrees to radians)
            self.current_joint_state = [float(self._deg2rad(x)) for x in data['position']]
            
            # Store electric current data
            self.electric_current = data['current']
            
            # Store firmware info
            self.product_id = data['product_id']
            self.firmware_version = data['firmware_version']
            
        except Exception as e:
            self.get_logger().error(f"Failed to read data: {e}")
            self.is_connected = False
            return
    
    # ==================== Coil Control Callbacks ====================
    def set_free_callback(self, msg: Bool):
        """Set joint custom mode (free mode)"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_free(msg.data)
            self.get_logger().info(f"Set free mode: {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to set free mode: {e}")
            self.is_connected = False
    
    def rom_write_callback(self, msg: Bool):
        """Write current settings to EEPROM"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        if msg.data:
            try:
                self.delto_client.rom_write()
                self.get_logger().info("EEPROM write successful")
            except Exception as e:
                self.get_logger().error(f"Failed to write EEPROM: {e}")
                self.is_connected = False
    
    def moving_avg_filter_callback(self, msg: Bool):
        """Enable/disable moving average filter"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_moving_average_filter(msg.data)
            self.get_logger().info(f"Moving average filter: {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to set moving average filter: {e}")
            self.is_connected = False
    
    # ==================== Grasp Mode Callbacks ====================
    def get_grasp_mode_callback(self, msg: Empty):
        """Get current grasp mode and publish response"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            mode = self.delto_client.get_grasp_mode()
            mode_msg = Int32()
            mode_msg.data = mode[0] if mode else 0
            self.grasp_mode_pub.publish(mode_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to get grasp mode: {e}")
            self.is_connected = False
    
    # ==================== Network Settings Callbacks ====================
    def set_ip_callback(self, msg: String):
        """Set gripper IP address (requires EEPROM write and restart)"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_ip(msg.data)
            self.get_logger().info(f"IP set to: {msg.data} (requires rom_write and restart)")
        except Exception as e:
            self.get_logger().error(f"Failed to set IP: {e}")
            self.is_connected = False
    
    def set_subnet_mask_callback(self, msg: String):
        """Set gripper subnet mask (requires EEPROM write and restart)"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_subnet_mask(msg.data)
            self.get_logger().info(f"Subnet mask set to: {msg.data} (requires rom_write and restart)")
        except Exception as e:
            self.get_logger().error(f"Failed to set subnet mask: {e}")
            self.is_connected = False
    
    def set_gateway_callback(self, msg: String):
        """Set gripper gateway (requires EEPROM write and restart)"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_gate_way(msg.data)
            self.get_logger().info(f"Gateway set to: {msg.data} (requires rom_write and restart)")
        except Exception as e:
            self.get_logger().error(f"Failed to set gateway: {e}")
            self.is_connected = False
    
    # ==================== Motion & Torque Callbacks ====================
    def set_step_callback(self, msg: Int32):
        """Set motion step value"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.set_motion_step(msg.data)
            self.get_logger().info(f"Motion step set to: {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to set motion step: {e}")
            self.is_connected = False
    
    def set_grasp_torque_callback(self, msg: Int32):
        """Set grasp torque value"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_grasp_torque(msg.data)
            self.get_logger().info(f"Grasp torque set to: {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to set grasp torque: {e}")
            self.is_connected = False
    
    def set_io_low_torque_callback(self, msg: Int32):
        """Set IO low torque value"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_io_low_torque(msg.data)
            self.get_logger().info(f"IO low torque set to: {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to set IO low torque: {e}")
            self.is_connected = False
    
    def set_io_high_torque_callback(self, msg: Int32):
        """Set IO high torque value"""
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_io_high_torque(msg.data)
            self.get_logger().info(f"IO high torque set to: {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Failed to set IO high torque: {e}")
            self.is_connected = False
    
    # ==================== Generic Coil Control ====================
    def set_coil_callback(self, msg: Int16MultiArray):
        """Generic coil write access
        
        msg.data format: [address, value]
        - address: Coil address (0: MOVING_AVERAGE_FILTER, 1: GRASP, 2: JOINT_CUSTOM_MODE, 3: EEPROM_WRITE)
        - value: 0 (False) or 1 (True)
        """
        if not self.is_connected:
            self.get_logger().error("Connection lost")
            return
        
        if len(msg.data) != 2:
            self.get_logger().error("Invalid coil data format. Expected [address, value]")
            return
        
        address = msg.data[0]
        value = bool(msg.data[1])
        
        try:
            self.delto_client.write_coil(address, value)
            self.get_logger().info(f"Coil {address} set to: {value}")
        except Exception as e:
            self.get_logger().error(f"Failed to set coil: {e}")
            self.is_connected = False
        
    def reconnect_callback(self):
        if not self.is_connected:
            if self.reconnect_attempts < self.max_reconnect_attempts:
                self.get_logger().info(f"Attempting to reconnect (attempt {self.reconnect_attempts + 1}/{self.max_reconnect_attempts})")
                
                try: 
                    self.connect()
                    self.reconnect_attempts += 1
                    
                    if self.is_connected:
                        self.get_logger().info("Reconnected successfully")
                        self.reconnect_attempts = 0
                        
                except Exception as e:
                    self.get_logger().error(f"Failed to reconnect: {e}")
                    self.reconnect_attempts += 1
            else:
                self.get_logger().error("Maximum reconnect attempts reached. Shutting down.")
                self.destroy_node()
        else:
            self.reconnect_attempts = 0
            
    # Connect to the delto gripper
    def set_gain_callback(self, msg):
        
        if len(msg.data) != 24:
            print(msg.data)
            self.get_logger().error("Invalid gain {0}".format(msg.data.size))    
            return
        
        self.delto_client.set_pgain(msg.data[0:12])
        self.delto_client.set_dgain(msg.data[12:24])
        pgain=self.delto_client.get_pgain()
        dgain=self.delto_client.get_dgain()
        #append pgain and dgain
        data= []
        data.extend(pgain)
        data.extend(dgain)
        print(data) 
        msg = Int16MultiArray()
        msg.data = data
        
        self.gain_pub.publish(msg)
        
        
        
    def connect(self) -> bool:

        if self.is_dummy:
            print("Dummy mode")
            return True

        print("Connecting to the delto gripper...")
        is_connected = self.delto_client.connect(self.get_parameter('ip').value,
                                         self.get_parameter('port').value,
                                         self.get_parameter('slaveID').value)
        self.is_connected = is_connected
        
        return is_connected
        
    def write_register_callback(self, msg):
        
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.write_registers(msg.data[0], msg.data[1:])
        except Exception as e:
            self.get_logger().error("Failed to write register: {0}".format(e))
            self.is_connected = False
            return
        
    def joint_state_publisher(self):

        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()

        joint_state_msg.name = ['F1M1', 'F1M2', 'F1M3', 'F1M4',
                                'F2M1', 'F2M2', 'F2M3', 'F2M4',
                                'F3M1', 'F3M2', 'F3M3', 'F3M4']

        joint_state_msg.position = self.current_joint_state
        self.joint_state_feedback.positions = joint_state_msg.position
        self.joint_state_pub.publish(joint_state_msg)
    # Get current position
    def get_position(self):

        if self.is_dummy:
            return self.current_joint_state

        if self.is_connected == False:
            self.get_logger().error("(get_position) Connection lost")
            return
        
        status = self.delto_client.get_position()
        return status

    def set_position(self, position):

        if self.is_dummy:
            self.current_joint_state = position
            return
        
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_position(position)
            
        except Exception as e:
            self.get_logger().error("(set_position) Failed to set position: {0}".format(e))
            self.is_connected = False
            return

    def set_motion_step(self, step):

        if self.is_dummy:
            return
        
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.set_step(step)
        except Exception as e:
            self.get_logger().error("Failed to set motion step: {0}".format(e))
            self.is_connected = False
            return

    def grasp_mode_callback(self, mode: Int32):
        
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.grasp_mode(mode.data)
        except Exception as e:
            self.get_logger().error("Failed to set grasp mode: {0}".format(e))
            self.is_connected = False
            return

    def grasp_callback(self, grasp: Bool):
        
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        try:
            self.delto_client.grasp(grasp.data)
        except Exception as e:
            self.get_logger().error("Failed to grasp: {0}".format(e))
            self.is_connected = False
            return

    def timer_callback(self):
        
        if not self.is_connected and self.reconnect_attempts <= 1:
            self.get_logger().error("Connection lost")
            return
        
        if self.is_connected:
            self.joint_state_publisher()
            self.electric_current_publisher()
    
    def electric_current_publisher(self):
        """Publish electric current data"""
        if not self.electric_current:
            return
        current_msg = Int16MultiArray()
        # Convert unsigned 16-bit to signed 16-bit
        current_msg.data = [int(x) if x < 32768 else int(x) - 65536 for x in self.electric_current]
        self.electric_current_pub.publish(current_msg)


    def goal_callback(self, goal_request):
        self.get_logger().info('Received goal')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Received cancel')
        return CancelResponse.ACCEPT

    # FollowJointTrajectory action server callback
    async def execute_callback(self, goal_handle):

        print('FollowJointTrajectory callback...')
        print(goal_handle.request.trajectory)
        goal = goal_handle.request.trajectory.points.copy()
        
        # download planned path from ros moveit
        self.joint_state_list = []

        if goal:
            self.joint_state_list = [p.positions for p in goal]
        else:
            self.stop_motion()
            return

        if self.joint_state_list:

            # print("joint_state_list: ", self.joint_state_list)
            # add first and last point to the trajectory
            new_array = [self.joint_state_list[0]]

            middle_point = self.joint_state_list[int(
                len(self.joint_state_list)/2)]
            new_array.append(middle_point)
            new_array.append(self.joint_state_list[-1])

            # set motion step by trajectory points
            self.set_motion_step(1)

            new_array = [[self._rad2deg(joints) for joints in subset]
                         for subset in new_array]
            # array = self.joint_state_list[-1]
            # array = [joint for joint in array]
            # print(new_array[-1])
            self._waypointMove(new_array, 0.5)
            # self.set_position(new_array[-1])

            # print("_waypointMoveSuccess")

            result = FollowJointTrajectory.Result()
            feedback_msg = FollowJointTrajectory.Feedback()

            feedback_msg.desired.positions = self.joint_state_feedback.positions
            feedback_msg.actual.positions = self.joint_state_feedback.positions

            goal_handle.publish_feedback(feedback_msg)

            time.sleep(0.01)

        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL

        print("success")
        return result

    def target_joint_callback(self, msg):

        if len(msg.data) != 12:
            self.get_logger().error("Invalid target joint state")
            return

        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        msg.data = [self._rad2deg(x) for x in msg.data]

        self.target_joint_state = msg.data
        # print("target_joint_state: ", self.target_joint_state)
        try:
            self.delto_client.set_position(self.target_joint_state)
        except Exception as e:
            self.get_logger().error("Failed to set target joint state: {0}".format(e))
            self.is_connected = False
            return

    def fixed_joint_callback(self, msg):
        if len(msg.data) != 12:
            self.get_logger().error("Invalid fixed joint state")
            return
    
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
    
    # Int16MultiArray의 data를 리스트로 변환
        self.fixed_joint_state = list(msg.data)
        print(self.fixed_joint_state)
    
        try:
            self.delto_client.fix_position(self.fixed_joint_state)
        except Exception as e:
            self.get_logger().error("Failed to set fixed joint state: {0}".format(e))
            self.is_connected = False
            return
    
    def waypointMove(self, waypointList, threshold):
        self.stop_thread = False
        self.waypoint_thread = threading.Thread(
            target=self._waypointMove, args=(waypointList, threshold))
        self.waypoint_thread.start()

    def stop_motion(self):
        
        if self.is_connected == False:
            self.get_logger().error("Connection lost")
            return
        
        self.delto_client.set_position(self.delto_client.get_position())
        self.stop_thread = True

    def _waypointMove(self, waypointList, threshold=0.3):

        self.stop_thread = False
        i = 0
        move_flag = False
        print("_waypointMove1")
        print("self.stop_thread: " + str(self.stop_thread))
        first_input_flag = True

        first_current_position = [0.0]*12  # float
        current_position = [0.0] * 12

        while not self.stop_thread:

            if (move_flag == False):
                # move to the next waypoint
                self.delto_client.set_position(waypointList[i])
                move_flag = True
                first_input_flag = True

            current_position = self.delto_client.get_position()

            if (first_input_flag):
                first_current_position = current_position
                first_input_flag = False

            error = []
            for a, b, c in zip(current_position, waypointList[i], first_current_position):

                if (b-c) < 0.0001:
                    error.append(0.0)
                else:
                    error.append(abs(((a-b)/(b-c))))

            if all(e < threshold for e in error):
                # arrived at the waypoint
                move_flag = False
                i += 1

            if (i >= len(waypointList)):
                self.stop_thread = True
                return

    def _deg2rad(self, deg):
        return deg * math.pi / 180.0

    def _rad2deg(self, rad):
        return rad * 180.0 / math.pi


def main(args=None):
    rclpy.init(args=args)

    delto_driver = DeltoROSDriver()
    connect = delto_driver.connect()

    if connect == False:
        delto_driver.get_logger().error("Init network connection failed.")

    time.sleep(0.1)
    delto_driver.get_logger().info("delto_driver initialized")

    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(delto_driver)
    executor.spin()
    executor.shutdown()


if __name__ == '__main__':
    main()
