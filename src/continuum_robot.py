#!/usr/bin/env python3

import numpy as np
from dynamixel_sdk import *
from keyboard import is_pressed
import time

class CR:
    def __init__(self, IDs, ID_map, control='pos'):
        self.IDs = IDs
        self.ID_map = ID_map
        
        self.pos_map = np.array([[2048, 2048],[2048, 2048]], dtype=np.int32)
        self.pwm_map = np.array([[0, 0],[0, 0]], dtype=np.int32)
        self.neutral_pos = np.zeros((2, 2), dtype=np.int32)
        self.curvatures = np.array([0.0, 0.0])

        self.control = control

        self.packetHandler = None
        self.groupSyncWritePos = None
        self.groupSyncWritePWM = None
        self.groupSyncRead = None
        self.portHandler = None
    
    def startup(self, port):
        self.portHandler = PortHandler(port)
        self.packetHandler = PacketHandler(2.0)

        goal_position_address = 116
        present_position_address = 132
        goal_pwm_address = 100
        data_length_4byte = 4
        data_length_2byte = 2

        self.groupSyncWritePos = GroupSyncWrite(self.portHandler, self.packetHandler, goal_position_address, data_length_4byte)
        self.groupSyncWritePWM = GroupSyncWrite(self.portHandler, self.packetHandler, goal_pwm_address, data_length_2byte)
        self.groupSyncRead  = GroupSyncRead(self.portHandler, self.packetHandler, present_position_address, data_length_4byte)

        if self.portHandler.openPort():
            print("Succeeded to open the port!")
        else:
            print("Failed to open the port!")
            exit()

        if self.portHandler.setBaudRate(3000000):
            print("Succeeded to change the baudrate!")
        else:
            print("Failed to change the baudrate!")
            exit()

        torque_on_address = 64
        data = 1

        for id in self.IDs:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(self.portHandler, id, torque_on_address, data)
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.packetHandler.getTxRxResult(dxl_comm_result))
            elif dxl_error != 0:
                print("%s" % self.packetHandler.getRxPacketError(dxl_error))
            else:
                print(f"Dynamixel ID:{id} has been successfully connected")

        for id in self.IDs:
            dxl_addparam_result = self.groupSyncRead.addParam(id)
            if dxl_addparam_result != True:
                print("[ID:%03d] groupSyncRead addparam failed" % id)
                exit()
        
        print("MANUAL TENSIONING MODE: Use the keyboard to adjust motors.")
        print("")
        print("0: Q/A")
        print("1: W/S")
        print("2: E/D")
        print("3: R/F")
        print("")
        print("Press C to confirm and exit.")
        print("")

        while True:
            if is_pressed('q'):
                self.pos_map[0][0] += 1
            elif is_pressed('a'):
                self.pos_map[0][0] -= 1
            elif is_pressed('w'):
                self.pos_map[1][0] += 1
            elif is_pressed('s'):
                self.pos_map[1][0] -= 1
            elif is_pressed('e'):
                self.pos_map[1][1] += 1
            elif is_pressed('d'):
                self.pos_map[1][1] -= 1
            elif is_pressed('r'):
                self.pos_map[0][1] += 1
            elif is_pressed('f'):
                self.pos_map[0][1] -= 1
            elif is_pressed('c'):
                break
            else:
                pass

            for segment in range(2):
                for tendon in range(2):
                    target_position = self.pos_map[segment][tendon]

                    param_goal_position_pos = [
                        DXL_LOBYTE(DXL_LOWORD(target_position)),
                        DXL_HIBYTE(DXL_LOWORD(target_position)),
                        DXL_LOBYTE(DXL_HIWORD(target_position)),
                        DXL_HIBYTE(DXL_HIWORD(target_position))
                    ]
            
                    dxl_addparam_result = self.groupSyncWritePos.addParam(self.ID_map[segment][tendon], param_goal_position_pos)
                    if not dxl_addparam_result:
                        print("[ID:%03d] groupSyncWritePos addparam failed" % self.ID_map[segment][tendon])
                        exit()

            dxl_comm_result = self.groupSyncWritePos.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.packetHandler.getTxRxResult(dxl_comm_result))

            self.groupSyncWritePos.clearParam()
            time.sleep(0.01)
            
        self.neutral_pos = self.pos_map
        print("MANUAL TENSIONING COMPLETE")
        print(f"Neutral Position: {self.neutral_pos}")
    
    def switch_control(self, new_control):
        if new_control == self.control:
            return 
            
        torque_enable_address = 64
        operating_mode_address = 11

        # Modes: 3 = Position Control, 16 = PWM Control
        mode_val = 3 if new_control == 'pos' else 16

        for id in self.IDs:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(self.portHandler, id, torque_enable_address, 0)
            if dxl_comm_result != COMM_SUCCESS:
                print(f"[ID:{id}] Failed to disable torque: %s" % self.packetHandler.getTxRxResult(dxl_comm_result))
        
        for id in self.IDs:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(self.portHandler, id, operating_mode_address, mode_val)
            if dxl_comm_result != COMM_SUCCESS:
                print(f"[ID:{id}] Failed to change mode: %s" % self.packetHandler.getTxRxResult(dxl_comm_result))
        
        for id in self.IDs:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(self.portHandler, id, torque_enable_address, 1)
            if dxl_comm_result != COMM_SUCCESS:
                print(f"[ID:{id}] Failed to enable torque: %s" % self.packetHandler.getTxRxResult(dxl_comm_result))

        self.control = new_control
        print(f"Control mode successfully switched to: {self.control}")

    def clip_pwm(self, pwm_array):
        return np.clip(pwm_array, -885, 885)

    def clip_pos(self, pos_array, min_pos=0, max_pos=4095):
        return np.clip(pos_array, min_pos, max_pos)

    def actuate(self, map, type='pos'):
        if type != self.control:
            self.switch_control(type)
        
        if type == 'pos':
            self.pos_map = self.clip_pos(map)
            for segment in range(2):
                for tendon in range(2):
                    target_position = int(self.pos_map[segment][tendon])

                    param_goal_position_pos = [
                        DXL_LOBYTE(DXL_LOWORD(target_position)),
                        DXL_HIBYTE(DXL_LOWORD(target_position)),
                        DXL_LOBYTE(DXL_HIWORD(target_position)),
                        DXL_HIBYTE(DXL_HIWORD(target_position))
                    ]
            
                    dxl_addparam_result = self.groupSyncWritePos.addParam(self.ID_map[segment][tendon], param_goal_position_pos)
                    if not dxl_addparam_result:
                        print("[ID:%03d] groupSyncWritePos addparam failed" % self.ID_map[segment][tendon])
                        exit()

            dxl_comm_result = self.groupSyncWritePos.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.packetHandler.getTxRxResult(dxl_comm_result))

            self.groupSyncWritePos.clearParam()

        elif type == 'pwm':
            self.pwm_map = self.clip_pwm(map)
            
            for segment in range(2):
                for tendon in range(2):
                    target_pwm = int(self.pwm_map[segment][tendon])

                    param_goal_pwm = [
                        DXL_LOBYTE(DXL_LOWORD(target_pwm)),
                        DXL_HIBYTE(DXL_LOWORD(target_pwm))
                    ]
            
                    dxl_addparam_result = self.groupSyncWritePWM.addParam(self.ID_map[segment][tendon], param_goal_pwm)
                    if not dxl_addparam_result:
                        print("[ID:%03d] groupSyncWritePWM addparam failed" % self.ID_map[segment][tendon])
                        exit()

            dxl_comm_result = self.groupSyncWritePWM.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.packetHandler.getTxRxResult(dxl_comm_result))

            self.groupSyncWritePWM.clearParam()
    
    def read_positions(self):
        present_position_address = 132
        data_length_4byte = 4
        
        # Transmit the SyncRead instruction and receive status packets
        dxl_comm_result = self.groupSyncRead.txRxPacket()
        if dxl_comm_result != COMM_SUCCESS:
            print("%s" % self.packetHandler.getTxRxResult(dxl_comm_result))
            # Return the last commanded positions as a fallback if communication fails
            return self.pos_map 

        # Using int32 since Dynamixel position registers are 4 bytes
        actual_positions = np.zeros((2, 2), dtype=np.int32)

        for segment in range(2):
            for tendon in range(2):
                motor_id = self.ID_map[segment][tendon]
                
                # Verify that the data actually arrived for this specific ID
                data_available = self.groupSyncRead.isAvailable(motor_id, present_position_address, data_length_4byte)
                if not data_available:
                    print(f"[ID:{motor_id}] groupSyncRead data not available")
                    return self.pos_map

                # Extract the 4-byte position data
                present_pos = self.groupSyncRead.getData(motor_id, present_position_address, data_length_4byte)
                actual_positions[segment][tendon] = present_pos

        return actual_positions
    
    def actuate_segs(self, type, vals):
        # +ve val = actuate towards magnets
        if type == 'pos':
            self.pos_map = self.read_positions()  #idk if this is needed but safe
            new_map = self.pos_map

            for seg in range(2):
                if seg == 0:
                    new_map[0][0] += vals[seg]
                    new_map[0][1] -= vals[seg]
                    new_map[1][0] -= vals[seg]
                    new_map[1][1] += vals[seg]
                else:
                    new_map[1][0] -= vals[seg]
                    new_map[1][1] += vals[seg]
            
            self.actuate(new_map, 'pos')
        
        elif type == 'pwm':
            new_map = np.zeros((2, 2), dtype=np.int32)

            for seg in range(2):
                if seg == 0:
                    new_map[0][0] += vals[seg]
                    new_map[0][1] -= vals[seg]
                    new_map[1][0] -= vals[seg]
                    new_map[1][1] += vals[seg]
                else:
                    new_map[1][0] -= vals[seg]
                    new_map[1][1] += vals[seg]
            
            self.actuate(new_map, 'pwm')
    
    def tighten(self, type, strength):
        if type == 'pwm':
            tightening_map = np.zeros((2, 2), dtype=np.int32)
        elif type == 'pos':
            self.pos_map = self.read_positions()  #idk if this is needed but safe
            tightening_map = self.pos_map

        tightening_map[0][0] -= strength
        tightening_map[0][1] -= strength
        tightening_map[1][0] += strength
        tightening_map[1][1] += strength

        self.actuate(tightening_map, type)
    
    def actuate_profile(self, type, profile, spacing_delay=0.05):
        profile_len = profile.shape[0]
        for i in range(profile_len):
            command = profile[i][:]
            self.actuate_segs(type, command)
            time.sleep(spacing_delay)
    
    def get_seg_err(self):
        error = np.array([0, 0], dtype=np.int32)
        diff = self.read_positions() - self.neutral_pos

        error[0] = diff[0][1] - diff[0][0]
        error[1] = diff[1][0] - diff[1][1]
        error[1] -= error[0]

        return error

