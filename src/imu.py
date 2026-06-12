#!/usr/bin/env python3

from multiprocessing import Process, shared_memory
import numpy as np
import time
import serial
import struct
import csv

IMU_SHAPE = (1, 6)  
IMU_DATA_TYPE = np.float64

class IMUReader(Process):
    def __init__(self, name, port, baudrate, stop_event):
        super().__init__(name=name)
        self.port = port
        self.baudrate = baudrate
        self.stop_event = stop_event

    def run(self):
        imu_mem = shared_memory.SharedMemory(name='imu_data')
        imu_output = np.ndarray(IMU_SHAPE, dtype=IMU_DATA_TYPE, buffer=imu_mem.buf)

        data_buffer = [] 
        
        # Format: '<' (Little Endian), 'H' (Unsigned Short), 'I' (Unsigned Int), '6i' (6 Integers)
        # Total packet size = 30 bytes
        packet_format = '<HI6i'
        packet_size = struct.calcsize(packet_format)
        
        byte_buffer = bytearray()

        try:
            ser = serial.Serial(self.port, self.baudrate, timeout=0)
        except serial.SerialException as e:
            print(f"IMUReader Error: Could not connect to {self.port}: {e}")
            return

        while not self.stop_event.is_set():
            bytes_waiting = ser.in_waiting
            if bytes_waiting > 0:
                byte_buffer.extend(ser.read(bytes_waiting))

                latest_packet_bytes = None

                # Process all complete packets in the buffer
                while len(byte_buffer) >= packet_size:
                    # Look for sync word (0xAA 0xBB in little endian)
                    if byte_buffer[0] == 0xAA and byte_buffer[1] == 0xBB:
                        # Extract the packet
                        latest_packet_bytes = byte_buffer[:packet_size]
                        # Remove it from the buffer
                        del byte_buffer[:packet_size]
                    else:
                        # Realign the stream if sync fails
                        del byte_buffer[0]

                # If we find a valid packet, push the freshest one
                if latest_packet_bytes is not None:
                    unpacked_data = struct.unpack(packet_format, latest_packet_bytes)
                    
                    # unpacked_data[0] is sync, [1] is hw timestamp, [2:8] are the IMU values
                    hw_micros = unpacked_data[1]
                    imu_values = [float(val) for val in unpacked_data[2:]]

                    # Update shared memory immediately
                    imu_output[0, :] = imu_values
                    
                    # Log both PC absolute time and hardware relative time
                    data_buffer.append([time.time(), hw_micros] + imu_values)

            # Sleep for 1ms to yield the CPU core. 
            time.sleep(0.001) 

        with open('imu.csv', mode='w', newline='') as csv_file:
            csv_writer = csv.writer(csv_file)
            csv_writer.writerow(['pc_timestamp', 'hw_micros', 'accel_x', 'accel_y', 'accel_z', 'gyro_x', 'gyro_y', 'gyro_z'])
            csv_writer.writerows(data_buffer)