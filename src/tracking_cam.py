#!/usr/bin/env python3

from multiprocessing import Process, shared_memory
import numpy as np
import depthai as dai
import time
import csv

FRAME_SHAPE = (1,2) 
FRAME_DATA_TYPE = np.float64

WALL_PXL = 660
IMG_HEIGHT = 400
PXL_2_MM = 1/8

def get_tip_pos(tip_mask):
    tip_pos = np.zeros((1, 2))
    y_s, x_s = np.where(tip_mask != 0)
    if np.size(x_s) != 0:
        tip_pos[0][0] = (WALL_PXL - np.average(x_s)) * PXL_2_MM
        tip_pos[0][1] = (IMG_HEIGHT - np.average(y_s)) * PXL_2_MM
        return tip_pos
    else:
        return None


class TrackingCam(Process):
    def __init__(self, name, stop_event):
        super().__init__(name=name)
        self.stop_event = stop_event

    def run(self):
        import cv2
        import depthai as dai
        import csv
        import time

        tip_pos_mem = shared_memory.SharedMemory(name='tip_pos')
        tip_pos_output = np.ndarray(FRAME_SHAPE, dtype=FRAME_DATA_TYPE, buffer=tip_pos_mem.buf)

        data_buffer = []

        with dai.Pipeline() as pipeline:
            cam = pipeline.create(dai.node.Camera)
            cam.build(dai.CameraBoardSocket.CAM_A, (3840, 2160), 42)
            
            # Set the manual focus (0-255)
            cam.initialControl.setManualFocus(180)
            
            # Request the output, scaled down by the ISP to 720p at 42 FPS
            videoQueue = cam.requestOutput((1280, 720), fps=42).createOutputQueue()
            pipeline.start()
            
            while pipeline.isRunning() and not self.stop_event.is_set():
                videoIn = videoQueue.tryGet() 
                if videoIn is not None:
                    frame = videoIn.getCvFrame()
                    frame = frame[0:400, 300:1000]

                    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
                    lower_hsv = np.array([10, 110, 100])
                    upper_hsv = np.array([20, 255, 255])
                    mask = cv2.inRange(hsv, lower_hsv, upper_hsv)

                    tip_pos = get_tip_pos(mask)
                    
                    if tip_pos is not None:
                        tip_pos_output[:] = tip_pos
                        data_buffer.append([time.time(), tip_pos[0][0], tip_pos[0][1]])

        # Write data from buffer to CSV file
        with open('tip_cam.csv', mode='w', newline='') as csv_file:
            csv_writer = csv.writer(csv_file)
            csv_writer.writerow(['timestamp', 'x', 'y'])
            csv_writer.writerows(data_buffer)