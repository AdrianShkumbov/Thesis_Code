#!/usr/bin/env python3

import numpy as np
import multiprocessing
import time
from multiprocessing import shared_memory

from tracking_cam import TrackingCam
from imu import IMUReader
from continuum_robot import CR

# Constants for creating shared memory of the right size for tip position
TIP_POS_SHAPE = (1, 2)  # [x, y] array
TIP_POS_DATA_TYPE = np.float64
TIP_POS_SIZE = int(np.dtype(TIP_POS_DATA_TYPE).itemsize * np.prod(TIP_POS_SHAPE))

# Constants for IMU shared memory
IMU_SHAPE = (1, 6)  # [ax, ay, az, gx, gy, gz]
IMU_DATA_TYPE = np.float64
IMU_SIZE = int(np.dtype(IMU_DATA_TYPE).itemsize * np.prod(IMU_SHAPE))

BOT_PORT = '/dev/ttyUSB0'
IMU_PORT = '/dev/ttyUSB1'

def release_shared_mem(name):
    shm = shared_memory.SharedMemory(name=name)
    shm.close()
    shm.unlink()

def plot_sensor_data():
    import pandas as pd
    import matplotlib.pyplot as plt

    colors = ['#0072B2', '#D55E00', '#009E73']

    print("\nGenerating plots...")
    
    try:
        df_cam = pd.read_csv('tip_cam.csv')
        df_imu = pd.read_csv('imu.csv')

        # Sync start time across both sensors using the PC timestamps
        start_time = min(df_cam['timestamp'].min(), df_imu['pc_timestamp'].min())
        
        df_cam['time_s'] = df_cam['timestamp'] - start_time
        df_imu['time_s'] = df_imu['pc_timestamp'] - start_time

        # Create a figure with 3 stacked subplots
        fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
        fig.suptitle('Continuum Robot Sensor Data', fontsize=16)

        # Plot Tip Position
        axes[0].plot(df_cam['time_s'], df_cam['x'], label='X Position', color=colors[0])
        axes[0].axhline(y=0, color='black', linestyle='--', alpha=0.8, label='Joining Wall')
        #axes[0].plot(df_cam['time_s'], df_cam['y'], label='Y Position', color='r')
        axes[0].set_title('Camera Tip Tracking')
        axes[0].set_ylabel('mm')
        axes[0].legend(loc='upper right')
        axes[0].grid(True, linestyle='--', alpha=0.7)

        # Plot IMU Accelerometer
        axes[1].plot(df_imu['time_s'], df_imu['accel_x'], label='Accel X', color=colors[1])
        #axes[1].plot(df_imu['time_s'], df_imu['accel_y'], label='Accel Y')
        #axes[1].plot(df_imu['time_s'], df_imu['accel_z'], label='Accel Z')
        axes[1].set_title('IMU Accelerometer')
        axes[1].set_ylabel('mgs')
        axes[1].legend(loc='upper right')
        axes[1].grid(True, linestyle='--', alpha=0.7)

        # Plot IMU Gyroscope
        #axes[2].plot(df_imu['time_s'], df_imu['gyro_x'], label='Gyro X')
        axes[2].plot(df_imu['time_s'], df_imu['gyro_y'], label='Gyro Y', color=colors[2])
        #axes[2].plot(df_imu['time_s'], df_imu['gyro_z'], label='Gyro Z')
        axes[2].set_title('IMU Gyroscope')
        axes[2].set_ylabel('mdps')
        axes[2].set_xlabel('Time (seconds)')
        axes[2].legend(loc='upper right')
        axes[2].grid(True, linestyle='--', alpha=0.7)

        plt.tight_layout()
        plt.show()

    except Exception as e:
        print(f"Could not plot data. Did the sensors record correctly? Error: {e}")


if __name__ == "__main__":
    multiprocessing.set_start_method("spawn") 

    # Creating shared memory to hold data from each process
    tip_pos_mem = shared_memory.SharedMemory(create=True, size=TIP_POS_SIZE, name="tip_pos")
    tip_pos = np.ndarray(shape=TIP_POS_SHAPE, dtype=TIP_POS_DATA_TYPE, buffer=tip_pos_mem.buf)

    imu_mem = shared_memory.SharedMemory(create=True, size=IMU_SIZE, name="imu_data")
    imu_data = np.ndarray(shape=IMU_SHAPE, dtype=IMU_DATA_TYPE, buffer=imu_mem.buf)

    stop_event = multiprocessing.Event()
    tip_cam = TrackingCam(name="tip_cam", stop_event=stop_event)
    imu = IMUReader(name="imu", port=IMU_PORT, baudrate=2000000, stop_event=stop_event)

    # Starting processes
    tip_cam.start()
    imu.start()
    
    # -----------------------------------------------------------------------------------------
    motor_ids = np.array([0, 1, 2, 3], dtype=np.uint8)
    motor_map = np.array([[0, 3], [1, 2]], dtype=np.uint8)  
    
    squiggly = CR(motor_ids, motor_map) # A cute name for a cute boy
    squiggly.startup(BOT_PORT)

    snap_triggered = False

    join = np.array([120, 0], dtype=np.int32)
    unjoin = np.array([-170, 0], dtype=np.int32)

    left = np.array([60, 0], dtype=np.int32)
    right = np.array([-60, 0], dtype=np.int32)

    comp_profile = np.genfromtxt('compensation_profile copy.csv', delimiter=',', dtype=np.int32)
    #comp_profile *= -1
    #print(comp_profile)

    #squiggly.tighten('pos', 25)
    #squiggly.neutral_pos = squiggly.pos_map
    
    seg_weights = np.array([0.25, 0.75])
    prev_accel = 0

    K_a = 0.03
    K_s = 0.4

    join = np.array([90, 0], dtype=np.int32)
    unjoin = np.array([-90, 0], dtype=np.int32)

    time.sleep(4)
    squiggly.actuate_segs('pos', join)
    time.sleep(2) # Allow for processes to warm up
    squiggly.actuate_segs('pos', unjoin)
    print("Starting Controller")
    time.sleep(0.05)

    start_time = time.time()
    while time.time()-start_time < 3:
        #print(f"Tip Pos: {tip_pos[0]}")
        #print(f"IMU Data: {imu_data[0]}") 
        
        accel_err = (K_a*imu_data[0][0]*seg_weights).astype(np.int32)
        seg_err = (K_s * squiggly.get_seg_err()).astype(np.int32)

        u = accel_err + seg_err
        squiggly.actuate_segs('pos', u)
        print(accel_err, seg_err)
        #time.sleep(0.05)
        
        '''
        # Compensation Profile Test
        time.sleep(1)
        squiggly.actuate_segs('pos', join)
        time.sleep(1)
        squiggly.actuate_segs('pos', unjoin)
        time.sleep(0.1)
        #squiggly.actuate_profile('pos', comp_profile)
        squiggly.actuate(neutral)
        #squiggly.actuate(squiggly.neutral_pos)
        time.sleep(1)
        break
        '''
        
        '''
        # IMU  Triggering Test
        if imu_data[0][0] > 1000 and not snap_triggered:
            snap_triggered = True
            print("Snap!")
            squiggly.tighten('pos', 80)
        '''

    # -----------------------------------------------------------------------------------------

    print("Shutting down processes and saving data...")
    stop_event.set()

    tip_cam.join()
    imu.join()
    print("Data saved successfully.")

    release_shared_mem("tip_pos")
    release_shared_mem("imu_data")

    print("Plotting Data")
    plot_sensor_data()
    