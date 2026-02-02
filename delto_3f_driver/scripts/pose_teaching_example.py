#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Delto 3F Gripper - Pose Teaching Example Script

ROS2-based pose hand teaching and saving workflow:
1. Joint Custom Mode ON - Freely move gripper by hand for teaching
2. Save current pose with keyboard signal
3. Set as Startup Pose
4. EEPROM Write for permanent storage
5. Gripper automatically moves to startup pose on power ON

ROS2 기반 포즈 핸드 티칭 및 저장 전체 플로우:
1. Joint Custom Mode ON - 손으로 자유롭게 티칭
2. 키보드 시그널로 현재 포즈 저장
3. 시작 포즈(Startup pose)로 설정
4. EEPROM Write로 영구 저장
5. 이후 전원 OFF/ON 시 설정된 시작 포즈로 자동 실행

Usage:
    ros2 run delto_3f_driver pose_teaching_example.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import Bool, Int32, Int16MultiArray, Float32MultiArray
from sensor_msgs.msg import JointState

import sys
import select
import termios
import tty
import threading
import math
import locale
import os


def is_korean_locale():
    """Check if system locale is Korean"""
    lang = os.environ.get('LANG', '') or os.environ.get('LC_ALL', '') or os.environ.get('LC_MESSAGES', '')
    return lang.startswith('ko')


# Localized messages
MESSAGES = {
    'en': {
        'title': "Delto 3F Gripper - Pose Teaching Example",
        'free_mode_on': "ON (Free Mode - Hand Teaching Enabled)",
        'free_mode_off': "OFF (Position Control Mode)",
        'joint_custom_mode': "Joint Custom Mode",
        'current_pose_saved': "[Current Pose] Saved to slot",
        'target_pose_saved': "[Target Pose] Saved to slot",
        'joint_state_rad': "Joint state (rad)",
        'invalid_pose_index': "Invalid pose index. Must be 1-30.",
        'pose_loaded': "Pose loaded - Gripper moving...",
        'startup_pose_set': "Startup Pose set to slot",
        'eeprom_saved': "Settings saved to EEPROM (Permanent Storage)",
        'eeprom_persist': "Settings will persist after power cycle.",
        'current_joint_state': "Current Joint State:",
        'waiting_connection': "Waiting for gripper connection...",
        'ready': "Ready! Waiting for keyboard input...",
        'hand_teaching_start': "Start hand teaching. You can freely move the gripper.",
        'hand_teaching_end': "Hand teaching ended. Returning to position control mode.",
        'exiting': "Exiting program...",
        'enter_pose_number': "Enter pose number (1-30, Enter to confirm):",
        'invalid_range': "Please enter a number in range 1-30",
        'invalid_number': "Please enter a valid number",
        'cancelled': "Cancelled",
        'input_prompt': "Input",
    },
    'ko': {
        'title': "Delto 3F Gripper - 포즈 티칭 예제",
        'free_mode_on': "ON (자유 모드 - 핸드 티칭 가능)",
        'free_mode_off': "OFF (위치 제어 모드)",
        'joint_custom_mode': "Joint Custom Mode",
        'current_pose_saved': "[현재 포즈] 저장 완료 - 슬롯",
        'target_pose_saved': "[타겟 포즈] 저장 완료 - 슬롯",
        'joint_state_rad': "조인트 상태 (rad)",
        'invalid_pose_index': "유효하지 않은 포즈 번호. 1-30 범위여야 합니다.",
        'pose_loaded': "포즈 로드 완료 - 그리퍼 이동 중...",
        'startup_pose_set': "시작 포즈(Startup Pose) 설정 - 슬롯",
        'eeprom_saved': "EEPROM에 설정 저장 완료 (영구 저장)",
        'eeprom_persist': "전원 재시작 후에도 설정이 유지됩니다.",
        'current_joint_state': "현재 조인트 상태:",
        'waiting_connection': "그리퍼 연결 대기 중...",
        'ready': "준비 완료! 키보드 입력을 기다립니다...",
        'hand_teaching_start': "핸드 티칭을 시작하세요. 그리퍼를 자유롭게 움직일 수 있습니다.",
        'hand_teaching_end': "핸드 티칭 종료. 위치 제어 모드로 복귀합니다.",
        'exiting': "프로그램을 종료합니다...",
        'enter_pose_number': "포즈 번호 입력 (1-30, Enter로 확인):",
        'invalid_range': "1-30 범위의 숫자를 입력하세요",
        'invalid_number': "유효한 숫자를 입력하세요",
        'cancelled': "취소됨",
        'input_prompt': "입력",
    }
}

# Select language based on locale
LANG = 'ko' if is_korean_locale() else 'en'
MSG = MESSAGES[LANG]


class PoseTeachingNode(Node):
    
    STARTUP_POSE_REGISTER = 63  # Startup pose register address
    
    def __init__(self):
        super().__init__('pose_teaching_example')
        
        qos_profile = QoSProfile(
            depth=2,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        
        # Current joint state
        self.current_joint_state = [0.0] * 12
        
        # Publishers
        self.set_free_pub = self.create_publisher(Bool, 'gripper/set_free', qos_profile)
        self.grasp_pub = self.create_publisher(Bool, 'gripper/grasp', qos_profile)
        self.save_current_pose_pub = self.create_publisher(Int32, 'gripper/save_current_pose', qos_profile)
        self.save_target_pose_pub = self.create_publisher(Int32, 'gripper/save_target_pose', qos_profile)
        self.load_pose_pub = self.create_publisher(Int32, 'gripper/load_pose', qos_profile)
        self.rom_write_pub = self.create_publisher(Bool, 'gripper/rom_write', qos_profile)
        self.write_register_pub = self.create_publisher(Int16MultiArray, 'gripper/write_register', qos_profile)
        self.target_joint_pub = self.create_publisher(Float32MultiArray, 'gripper/target_joint', qos_profile)
        
        # Subscribers
        self.joint_state_sub = self.create_subscription(
            JointState, 'gripper/joint_states', self.joint_state_callback, qos_profile)
        
        self.get_logger().info("=" * 60)
        self.get_logger().info(MSG['title'])
        self.get_logger().info("=" * 60)
        
    def joint_state_callback(self, msg: JointState):
        """Update current joint state from gripper"""
        self.current_joint_state = list(msg.position)
    
    def set_joint_custom_mode(self, enable: bool):
        """Enable/Disable Joint Custom Mode (Free Mode)
        
        When enabled, gripper joints can be moved freely by hand for teaching.
        """
        msg = Bool()
        msg.data = enable
        self.set_free_pub.publish(msg)
        
        mode_str = MSG['free_mode_on'] if enable else MSG['free_mode_off']
        self.get_logger().info(f"[Topic: gripper/set_free | Type: std_msgs/Bool]")
        self.get_logger().info(f"{MSG['joint_custom_mode']}: {mode_str}")
    
    def save_current_pose(self, pose_index: int):
        """Save current pose to specified index (1-30)
        
        Save current gripper position. (Uses register 70)
        """
        if pose_index < 1 or pose_index > 30:
            self.get_logger().error(MSG['invalid_pose_index'])
            return False
        
        msg = Int32()
        msg.data = pose_index
        self.save_current_pose_pub.publish(msg)
        
        self.get_logger().info(f"[Topic: gripper/save_current_pose | Type: std_msgs/Int32]")
        self.get_logger().info(f"{MSG['current_pose_saved']} {pose_index}")
        self.get_logger().info(f"{MSG['joint_state_rad']}: {[round(j, 3) for j in self.current_joint_state]}")
        return True
    
    def save_target_pose(self, pose_index: int):
        """Save target pose to specified index (1-30)
        
        Save current target position. (Uses register 108)
        """
        if pose_index < 1 or pose_index > 30:
            self.get_logger().error(MSG['invalid_pose_index'])
            return False
        
        msg = Int32()
        msg.data = pose_index
        self.save_target_pose_pub.publish(msg)
        
        self.get_logger().info(f"[Topic: gripper/save_target_pose | Type: std_msgs/Int32]")
        self.get_logger().info(f"{MSG['target_pose_saved']} {pose_index}")
        return True
    
    def load_pose(self, pose_index: int):
        """Load pose from specified index (1-30)
        
        Load saved pose and move gripper to that position.
        """
        if pose_index < 1 or pose_index > 30:
            self.get_logger().error(MSG['invalid_pose_index'])
            return False
        
        msg = Int32()
        msg.data = pose_index
        self.load_pose_pub.publish(msg)
        
        self.get_logger().info(f"[Topic: gripper/load_pose | Type: std_msgs/Int32]")
        self.get_logger().info(f"Pose {pose_index} - {MSG['pose_loaded']}")
        return True
    
    def set_startup_pose(self, pose_index: int):
        """Set startup pose (write pose number to register 63)
        
        Gripper will automatically move to this pose on power ON.
        """
        if pose_index < 1 or pose_index > 30:
            self.get_logger().error(MSG['invalid_pose_index'])
            return False
        
        # Write pose index to register 63 (START_MOTION)
        msg = Int16MultiArray()
        msg.data = [self.STARTUP_POSE_REGISTER, pose_index]
        self.write_register_pub.publish(msg)
        
        self.get_logger().info(f"[Topic: gripper/write_register | Type: std_msgs/Int16MultiArray]")
        self.get_logger().info(f"{MSG['startup_pose_set']} {pose_index}")
        return True
    
    def eeprom_write(self):
        """Write current settings to EEPROM (Permanent Storage)
        
        Saved settings persist after power OFF/ON.
        """
        msg = Bool()
        msg.data = True
        self.rom_write_pub.publish(msg)
        
        self.get_logger().info(f"[Topic: gripper/rom_write | Type: std_msgs/Bool]")
        self.get_logger().info(MSG['eeprom_saved'])
        self.get_logger().info(MSG['eeprom_persist'])
    
    def print_current_pose(self):
        """Print current joint positions"""
        self.get_logger().info("-" * 50)
        self.get_logger().info(MSG['current_joint_state'])
        for i, pos in enumerate(self.current_joint_state):
            finger = (i // 4) + 1
            motor = (i % 4) + 1
            deg = math.degrees(pos)
            self.get_logger().info(f"  F{finger}M{motor}: {pos:.4f} rad ({deg:.2f} deg)")
        self.get_logger().info("-" * 50)


def get_key(settings):
    """Get keyboard input"""
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def get_pose_number(settings, node, max_digits=2):
    """Get multi-digit pose number input (1-30)"""
    node.get_logger().info(MSG['enter_pose_number'])
    digits = ""
    while True:
        key = get_key(settings)
        if key == '':
            continue
        if key == '\r' or key == '\n':  # Enter
            if digits:
                try:
                    num = int(digits)
                    if 1 <= num <= 30:
                        return num
                    else:
                        node.get_logger().warn(MSG['invalid_range'])
                        digits = ""
                except ValueError:
                    node.get_logger().warn(MSG['invalid_number'])
                    digits = ""
            continue
        if key == '\x1b':  # ESC - cancel
            node.get_logger().info(MSG['cancelled'])
            return None
        if key.isdigit():
            digits += key
            if len(digits) >= max_digits:
                try:
                    num = int(digits)
                    if 1 <= num <= 30:
                        return num
                    else:
                        node.get_logger().warn(MSG['invalid_range'])
                        digits = ""
                except ValueError:
                    digits = ""
            else:
                print(f"\r{MSG['input_prompt']}: {digits}", end="", flush=True)


def print_help():
    """Print keyboard controls help"""
    if LANG == 'ko':
        help_text = """
╔════════════════════════════════════════════════════════════════════╗
║             Delto 3F Gripper - Pose Teaching Controls              ║
╠════════════════════════════════════════════════════════════════════╣
║  [f] - Joint Custom Mode ON (자유 모드 - 핸드 티칭 시작)           ║
║  [l] - Joint Custom Mode OFF (위치 제어 모드로 복귀)               ║
║                                                                    ║
║  [p] - 현재 포즈 출력                                              ║
║                                                                    ║
║  ==================== 포즈 저장 (1-30) ====================        ║
║  [c] - 현재 포즈 저장 (Save Current Pose) - 레지스터 70            ║
║  [t] - 타겟 포즈 저장 (Save Target Pose) - 레지스터 108            ║
║                                                                    ║
║  ==================== 포즈 로드 (1-30) ====================        ║
║  [r] - 포즈 로드 (Load Pose) - 저장된 포즈로 이동                  ║
║                                                                    ║
║  ==================== 시스템 설정 ====================             ║
║  [s] - 시작 포즈(Startup Pose) 설정 (1-30) - 레지스터 63           ║
║  [w] - EEPROM Write (설정 영구 저장)                               ║
║                                                                    ║
║  [h] - 도움말 출력                                                 ║
║  [q] or [ESC] - 종료                                               ║
╚════════════════════════════════════════════════════════════════════╝
"""
    else:
        help_text = """
╔════════════════════════════════════════════════════════════════════╗
║             Delto 3F Gripper - Pose Teaching Controls              ║
╠════════════════════════════════════════════════════════════════════╣
║  [f] - Joint Custom Mode ON (Free Mode - Start Hand Teaching)      ║
║  [l] - Joint Custom Mode OFF (Return to Position Control)          ║
║                                                                    ║
║  [p] - Print Current Pose                                          ║
║                                                                    ║
║  ==================== Save Pose (1-30) ====================        ║
║  [c] - Save Current Pose - Register 70                             ║
║  [t] - Save Target Pose - Register 108                             ║
║                                                                    ║
║  ==================== Load Pose (1-30) ====================        ║
║  [r] - Load Pose - Move to Saved Pose                              ║
║                                                                    ║
║  ==================== System Settings ====================         ║
║  [s] - Set Startup Pose (1-30) - Register 63                       ║
║  [w] - EEPROM Write (Permanent Storage)                            ║
║                                                                    ║
║  [h] - Show Help                                                   ║
║  [q] or [ESC] - Quit                                               ║
╚════════════════════════════════════════════════════════════════════╝
"""
    print(help_text)


def main(args=None):
    rclpy.init(args=args)
    
    node = PoseTeachingNode()
    
    # Save terminal settings
    settings = termios.tcgetattr(sys.stdin)
    
    # Spin in background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    
    print_help()
    
    # Wait for connection
    node.get_logger().info(MSG['waiting_connection'])
    rclpy.spin_once(node, timeout_sec=1.0)
    node.get_logger().info(MSG['ready'])
    
    try:
        while rclpy.ok():
            key = get_key(settings)
            
            if key == '':
                continue
            
            # Normal key handling
            if key == 'f' or key == 'F':
                # Joint Custom Mode ON
                node.set_joint_custom_mode(True)
                node.get_logger().info(MSG['hand_teaching_start'])
                
            elif key == 'l' or key == 'L':
                # Joint Custom Mode OFF
                node.set_joint_custom_mode(False)
                node.get_logger().info(MSG['hand_teaching_end'])
                
            elif key == 'p' or key == 'P':
                # Print current pose
                node.print_current_pose()
                
            elif key == 'c' or key == 'C':
                # Save current pose
                pose_num = get_pose_number(settings, node)
                if pose_num:
                    node.save_current_pose(pose_num)
                    
            elif key == 't' or key == 'T':
                # Save target pose
                pose_num = get_pose_number(settings, node)
                if pose_num:
                    node.save_target_pose(pose_num)
                    
            elif key == 'r' or key == 'R':
                # Load pose
                pose_num = get_pose_number(settings, node)
                if pose_num:
                    node.load_pose(pose_num)
                
            elif key == 's' or key == 'S':
                # Set startup pose
                pose_num = get_pose_number(settings, node)
                if pose_num:
                    node.set_startup_pose(pose_num)
                
            elif key == 'w' or key == 'W':
                # EEPROM Write - 바로 적용
                node.eeprom_write()
                    
            elif key == 'h' or key == 'H':
                # Help
                print_help()
                
            elif key == 'q' or key == 'Q' or key == '\x1b':  # ESC
                # Quit
                node.get_logger().info(MSG['exiting'])
                break
                
    except Exception as e:
        node.get_logger().error(f"Error: {e}")
        
    finally:
        # Restore terminal settings
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        
        # Ensure Joint Custom Mode is OFF before exit
        node.set_joint_custom_mode(False)
        
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
