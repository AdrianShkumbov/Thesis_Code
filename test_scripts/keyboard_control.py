#!/usr/bin/env python3

from dynamixel_sdk import *
from keyboard import is_pressed
import numpy as np
import time


portHandler = PortHandler('/dev/ttyUSB0')
packetHandler = PacketHandler(2.0)

goal_position_address = 116
present_position_address = 132
data_length_4byte = 4
groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, goal_position_address, data_length_4byte)
groupSyncRead  = GroupSyncRead(portHandler, packetHandler, present_position_address, data_length_4byte)

if portHandler.openPort():
  print("Succeeded to open the port!")
else:
  print("Failed to open the port!")
  exit()

if portHandler.setBaudRate(3000000):
  print("Succeeded to change the baudrate!")
else:
  print("Failed to change the baudrate!")
  exit()

dxl_ids = np.array([0, 1, 2, 3])

id_map = np.array([[0, 3], [1, 2]])

neutral = np.array([[2048, 2048], [2048, 2048]])
pos_map = np.array([[2048, 2048], [2048, 2048]])

error = np.array([0, 0])

torque_on_address = 64
data = 1

for id in dxl_ids:
    dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(portHandler, id, torque_on_address, data)
    if dxl_comm_result != COMM_SUCCESS:
        print("%s" % packetHandler.getTxRxResult(dxl_comm_result))
    elif dxl_error != 0:
        print("%s" % packetHandler.getRxPacketError(dxl_error))
    else:
        print(f"Dynamixel ID:{id} has been successfully connected")

for id in dxl_ids:
    dxl_addparam_result = groupSyncRead.addParam(id)
    if dxl_addparam_result != True:
        print("[ID:%03d] groupSyncRead addparam failed" % id)
        exit()

while True:
    if is_pressed('a'):
        pos_map[0][0] += 1
        pos_map[0][1] -= 1

        pos_map[1][0] -= 1
        pos_map[1][1] += 1

    elif is_pressed('d'):
        pos_map[0][0] -= 1
        pos_map[0][1] += 1

        pos_map[1][0] += 1
        pos_map[1][1] -= 1
    
    elif is_pressed('w'):
        pos_map[1][0] += 1
        pos_map[1][1] -= 1
    
    elif is_pressed('s'):
        pos_map[1][0] -= 1
        pos_map[1][1] += 1

    elif is_pressed('q'):
        break
    else:
        pass

    for segment in range(2):
        for tendon in range(2):
            target_position = pos_map[segment][tendon]

            param_goal_position_pos = [
                DXL_LOBYTE(DXL_LOWORD(target_position)),
                DXL_HIBYTE(DXL_LOWORD(target_position)),
                DXL_LOBYTE(DXL_HIWORD(target_position)),
                DXL_HIBYTE(DXL_HIWORD(target_position))
            ]
    
            dxl_addparam_result = groupSyncWrite.addParam(id_map[segment][tendon], param_goal_position_pos)
            if not dxl_addparam_result:
                print("[ID:%03d] groupSyncWrite addparam failed" % id_map[segment][tendon])
                exit()

    dxl_comm_result = groupSyncWrite.txPacket()
    if dxl_comm_result != COMM_SUCCESS:
        print("%s" % packetHandler.getTxRxResult(dxl_comm_result))

    groupSyncWrite.clearParam()
    
    diff = pos_map-neutral
    error[0] = diff[0][1] - diff[0][0] 
    error[1] = diff[1][0] - diff[1][1]
    error[1] -= error[0]
    print(error)
    print("")
    time.sleep(0.001)

portHandler.closePort()