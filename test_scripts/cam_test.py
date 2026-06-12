#!/usr/bin/env python3

import cv2
import depthai as dai
import numpy as np


def get_tip_pos(tip_mask):
    y_s, x_s = np.where(tip_mask != 0)
    if np.size(x_s) != 0:
        cent_x = np.average(x_s)
        cent_y = np.average(y_s)
        return cent_x, cent_y
    else:
        return None, None

# Create pipeline
with dai.Pipeline() as pipeline:
    cam = pipeline.create(dai.node.Camera)
    
    cam.build(dai.CameraBoardSocket.CAM_A, (3840, 2160), 42)
    
    # Set the manual focus (0-255)
    cam.initialControl.setManualFocus(180)
    
    # Request the output, scaled down by the ISP to 720p at 42 FPS
    videoQueue = cam.requestOutput((1280, 720), fps=42).createOutputQueue()

    # Connect to device and start pipeline
    pipeline.start()
    while pipeline.isRunning():
        videoIn = videoQueue.get()
        assert isinstance(videoIn, dai.ImgFrame)
        
        frame = videoIn.getCvFrame()
        frame = frame[0:400, 300:1000]
        #cv2.imwrite("frame.png", frame)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_hsv = np.array([10, 110, 100])
        upper_hsv = np.array([20, 255, 255])
        mask = cv2.inRange(hsv, lower_hsv, upper_hsv)

        tip_pos = get_tip_pos(mask)
        result = cv2.bitwise_and(frame, frame, mask=cv2.bitwise_not(mask))
        
        if tip_pos[0] is not None:
            result = cv2.circle(result, (int(tip_pos[0]), int(tip_pos[1])), 5, (0, 0, 255), -1)
            print(tip_pos)

        cv2.imshow("video", result)

        if cv2.waitKey(1) == ord("q"):
            break