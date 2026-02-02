from delto_utility.delto_3f_enum import Delto3F, Delto3FCoils, Delto3FHoldingRegisters, Delto3FInputRegisters
from pymodbus.client import ModbusTcpClient
import rclpy
import sys
import os
import threading
import struct

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


'''
default values
IP = '169.254.186.72'
PORT = 502
SUBNET_MASK = '255.255.255.0'
DEFAULT_GATEWAY = '192.168.1.1'
'''


class Communication:
    '''
    Communication sends command and receives data from Delto Gripper
    '''

    def __init__(self, dummy=False):
        self.client = None
        self.slaveID = 0
        self.dummy = dummy
        self.lock = threading.Lock()

    def __del__(self):
        self.disconnect()

    def write_registers(self, address, values):
        self.client.write_registers(
            address=address, values=values, slave=self.slaveID)

    def connect(self, ip, port, slaveID=1):
        '''
        Connect to Delto Gripper
        '''

        self.slaveID = slaveID
        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)

            return

        self.client = ModbusTcpClient(host=ip, port=port)
        return self.client.connect()

    def disconnect(self):
        '''
        Disconnect from Delto Gripper
        '''
        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)
            return

        # self.client.close()

    def get_all_input_registers(self):
        """Read all input registers at once (address 0-25)
        
        Returns:
            dict: Dictionary containing:
                - 'product_id': int
                - 'firmware_version': int
                - 'position': list[float] (12 values in degrees)
                - 'current': list[int] (12 values, electric current)
        """
        if self.dummy:
            return {
                'product_id': 0,
                'firmware_version': 0,
                'position': [0.0] * 12,
                'current': [0] * 12
            }
        
        with self.lock:
            # Read all 26 input registers at once (address 0-25)
            response = self.client.read_input_registers(
                address=0,
                count=26,
                slave=self.slaveID
            )
            
            if response.isError():
                raise Exception(f"Failed to read input registers: {response}")
            
            registers = response.registers
            
            # Parse position data (address 2-13)
            position = []
            for i in range(12):
                val = registers[2 + i]
                # Convert unsigned to signed and scale
                val = (val if val < 32768 else val - 65536) / 10.0
                position.append(val)
            
            # Parse current data (address 14-25)
            current = list(registers[14:26])
            
            return {
                'product_id': registers[0],
                'firmware_version': registers[1],
                'position': position,
                'current': current
            }

    def get_position(self):

        if self.dummy:
            status = [0]*12
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)

            return status

        # status = []
        status = self.client.read_input_registers(
            address=Delto3FInputRegisters.MOTOR1_CURRENT_POSITION.value,
            count=Delto3F.MOTOR_NUM.value,
            slave=self.slaveID).registers

        for i in range(Delto3F.MOTOR_NUM.value):
            # stats = self.client.read_input_registers(
            #     address=Delto3FInputRegisters.MOTOR1_CURRENT_POSITION.value + i,
            #     count=1,
            #     slave=self.slaveID).registers
            status[i] = (status[i] if status[i] <
                         32768 else status[i] - 65536)/10.0
            # unsigned 8bit to singed 8 bit
            # stats = (stats[0] if stats[0] < 32768 else stats[0] - 65536)/10.0
            # status.append(struct.unpack('h', struct.pack('H', stats[0]))[0]/10)
            # status.append(stats)
        return status

    def get_high_force(self):

        with self.lock:
            high_force = self.client.read_input_registers(address=Delto3FInputRegisters.IO_HIGH_FORCE.value,
                                                          count=1,
                                                          slave=self.slaveID).registers
        return high_force[0]

    def get_low_force(self):

        with self.lock:
            low_force = self.client.read_input_registers(address=Delto3FInputRegisters.IO_LOW_FORCE.value,
                                                         count=1,
                                                         slave=self.slaveID).registers
        return low_force[0]

    def set_position(self, position: list[float]):

        if (self.dummy):
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)

            return

        if (len(position) != 12):
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name +
                                         " position size is not 12")
            return

        with self.lock:

            intPosion = list(map(lambda x: struct.unpack(
                'H', struct.pack('h', int((x*10))))[0], position))
            self.client.write_registers(
                address=72, values=intPosion, slave=self.slaveID)

    def get_pgain(self):
        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)

            return

        with self.lock:
            pGain = self.client.read_holding_registers(address=Delto3FHoldingRegisters.MOTOR1_PGAIN.value,
                                                       count=Delto3F.MOTOR_NUM.value,
                                                       slave=self.slaveID).registers
        return pGain

    def set_pgain(self, pGain: list[int]):
        # print("setPGain", pGain)
        pGain = list(pGain)
        print("setPGain", pGain)
        self.client.write_registers(address=Delto3FHoldingRegisters.MOTOR1_PGAIN.value,
                                    values=pGain, slave=self.slaveID)

    def get_dgain(self):
        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)

            return

        with self.lock:
            dGain = self.client.read_holding_registers(address=Delto3FHoldingRegisters.MOTOR1_DGAIN.value,
                                                       count=Delto3F.MOTOR_NUM.value,
                                                       slave=self.slaveID).registers
        return dGain

    def set_dgain(self, dGain: list[int]):
        self.client.write_registers(address=Delto3FHoldingRegisters.MOTOR1_DGAIN.value,
                                    values=dGain,
                                    slave=self.slaveID)

    def set_free(self, isFree: bool):

        self.client.write_coil(
            address=Delto3FCoils.JOINT_CUSTOM_MODE.value, value=isFree, slave=self.slaveID)

    def grasp_mode(self, mode):
        if (mode == 0):
            self.grasp(False)
        else:
            self.client.write_register(address=Delto3FHoldingRegisters.GRASP_MODE.value,
                                       value=mode,
                                       slave=self.slaveID)

            self.grasp(True)

    def get_grasp_mode(self):

        with self.lock:
            mode = self.client.read_holding_registers(address=Delto3FHoldingRegisters.GRASP_MODE.value,
                                                    count=1,
                                                    slave=self.slaveID).registers

        return mode

    def grasp(self, isGrasp: bool):
        with self.lock:
            print("Grasp", isGrasp)
            self.client.write_coil(address=Delto3FCoils.GRASP.value,
                                   value=isGrasp,
                                   slave=self.slaveID)

    def set_step(self, step):

        if (step < 1):
            step = 1
        elif (step > 32767):
            step = 32767

        self.client.write_register(address=Delto3FHoldingRegisters.MOTION_STEP.value,
                                   value=step, slave=self.slaveID)

    def rom_write(self):
        self.client.write_coil(address=Delto3FCoils.EEPROM_WRITE.value,
                               value=True,
                               slave=self.slaveID)

    def set_ip(self, ip: str):

        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)
            return

        ip = ip.split('.')

        if len(ip) != 4:

            rclpy.Node.get_logger().error(rclpy.Node.get_name() +
                                          ": " +
                                          "Invalid IP address")
            return

        ip = list(map(int, ip))

        self.client.write_registers(address=Delto3FHoldingRegisters.ETHERNET_IP_CLASS_A.value,
                                    values=ip,
                                    slave=self.slaveID)

    def set_subnet_mask(self, subnet_mask: str):

        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)
            return

        subnet_mask = subnet_mask.split('.')

        if len(subnet_mask) != 4:

            rclpy.Node.get_logger().error(rclpy.Node.get_name() +
                                          ": " +
                                          "Invalid subnet mask")
            return

        subnet_mask = list(map(int, subnet_mask))
        self.client.write_registers(Delto3FHoldingRegisters.ETHERNET_SUBNET_MASK_A.value,
                                    values=subnet_mask,
                                    slave=self.slaveID)

    def set_gate_way(self, gateway: str):

        if self.dummy:
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)
            return

        gateway = gateway.split('.')

        if len(gateway) != 4:

            rclpy.Node.get_logger().error(rclpy.Node.get_name() +
                                          ": " +
                                          "Invalid gateway")
            return

        gateway = list(map(int, gateway))
        self.client.write_registers(Delto3FHoldingRegisters.ETHERNET_GATEWAY_A.value,
                                    values=gateway,
                                    slave=self.slaveID)

    def fix_position(self, position: list):
        """_summary_
        accessible from firmware version 1.5 or higher
        Args:
            position (list): [0, 1] 0: free, 1: fix
        """
        if (self.dummy):
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name)
            return

        if (len(position) != 12):
            rclpy.Node.get_logger().info(rclpy.Node.get_name() +
                                         ": " +
                                         sys._getframe().f_code.co_name +
                                         " position size is not 12")
            return

        with self.lock:
            # print(position)
            self.client.write_registers(
                address=Delto3FHoldingRegisters.MOTOR1_FIXED_POSITION.value, values=position, slave=self.slaveID)

    def load_pose(self, pose_index: int):
        """Load saved pose and move gripper to that position
        accessible from firmware version 1.5 or higher
        """
        with self.lock:
            self.client.write_register(
                address=Delto3FHoldingRegisters.MOTION_LOAD.value, value=pose_index, slave=self.slaveID)

    def save_current_pose(self, pose_index: int):
        """Save current gripper position to specified index (1-30)
        Uses MOTION_SAVE register (70)
        accessible from firmware version 1.5 or higher
        """
        with self.lock:
            self.client.write_register(
                address=Delto3FHoldingRegisters.MOTION_SAVE.value, value=pose_index, slave=self.slaveID)

    def save_target_pose(self, pose_index: int):
        """Save target position to specified index (1-30)
        Uses SAVE_TARGET_POSITION register (108)
        accessible from firmware version 1.5 or higher
        """
        with self.lock:
            self.client.write_register(
                address=Delto3FHoldingRegisters.SAVE_TARGET_POSITION.value, value=pose_index, slave=self.slaveID)

    def write_coil(self, address: int, value: bool):
        """Write a single coil value
        
        Args:
            address: Coil address (0: MOVING_AVERAGE_FILTER, 1: GRASP, 2: JOINT_CUSTOM_MODE, 3: EEPROM_WRITE)
            value: True or False
        """
        with self.lock:
            self.client.write_coil(address=address, value=value, slave=self.slaveID)

    def set_moving_average_filter(self, enable: bool):
        """Enable/disable moving average filter"""
        with self.lock:
            self.client.write_coil(
                address=Delto3FCoils.MOVING_AVERAGE_FILTER.value,
                value=enable,
                slave=self.slaveID
            )

    def set_grasp_torque(self, torque: int):
        """Set grasp torque value"""
        with self.lock:
            self.client.write_register(
                address=Delto3FHoldingRegisters.GRASP_TORQUE.value,
                value=torque,
                slave=self.slaveID
            )

    def set_io_low_torque(self, torque: int):
        """Set IO low torque value"""
        with self.lock:
            self.client.write_register(
                address=Delto3FHoldingRegisters.IO_LOW_TORQUE.value,
                value=torque,
                slave=self.slaveID
            )

    def set_io_high_torque(self, torque: int):
        """Set IO high torque value"""
        with self.lock:
            self.client.write_register(
                address=Delto3FHoldingRegisters.IO_HIGH_TORQUE.value,
                value=torque,
                slave=self.slaveID
            )


'''
change ip Example 

    comm = Communication()
    comm.connect('169.254.186.72',502)
    comm.set_ip('169.254.186.73')
    comm.rom_write()

    The changed IP is applied only after restarting the power.

'''
