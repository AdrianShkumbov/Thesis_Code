#!/usr/bin/env python3

import serial
import sys
import struct
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore
from collections import deque

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyUSB1'  # Update to your exact port!
BAUD_RATE = 2000000
MAX_POINTS = 500

# Create rolling buffers
accel_x = deque([0.0] * MAX_POINTS, maxlen=MAX_POINTS)
accel_y = deque([0.0] * MAX_POINTS, maxlen=MAX_POINTS)
accel_z = deque([0.0] * MAX_POINTS, maxlen=MAX_POINTS)
gyro_x = deque([0.0] * MAX_POINTS, maxlen=MAX_POINTS)
gyro_y = deque([0.0] * MAX_POINTS, maxlen=MAX_POINTS)
gyro_z = deque([0.0] * MAX_POINTS, maxlen=MAX_POINTS)

# --- BINARY PACKET SETUP ---
# '<' (Little Endian), 'H' (Unsigned Short), 'I' (Unsigned Int), '6i' (6 Integers)
# Total packet size = 30 bytes
PACKET_FORMAT = '<HI6i'
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)
byte_buffer = bytearray()  # Persistent buffer across UI frames

# --- SERIAL SETUP ---
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0)
except serial.SerialException as e:
    print(f"Error connecting to {SERIAL_PORT}: {e}")
    sys.exit(1)

# --- GUI SETUP ---
app = pg.mkQApp("IMU Real-Time Dashboard")
win = pg.GraphicsLayoutWidget(show=True, title="LSM6DSV16X High-Speed Binary Dashboard")
win.resize(1000, 700)
win.setBackground('w')

# --- Top Plot: Accelerometer ---
p1 = win.addPlot(title="Acceleration (mg)")
p1.setYRange(-4000, 4000)  # Correctly reflects +/- 4g hardware limit
p1.addLegend()
p1.showGrid(x=True, y=True, alpha=0.3)

curve_ax = p1.plot(pen=pg.mkPen('r', width=2), name='Acc X')
curve_ay = p1.plot(pen=pg.mkPen('g', width=2), name='Acc Y')
curve_az = p1.plot(pen=pg.mkPen('b', width=2), name='Acc Z')

win.nextRow()

# --- Bottom Plot: Gyroscope ---
p2 = win.addPlot(title="Rotation Rate (mdps)")
p2.setYRange(-500000, 500000)  # Correctly reflects +/- 500 dps hardware limit
p2.addLegend()
p2.showGrid(x=True, y=True, alpha=0.3)

p2.setXLink(p1)

curve_gx = p2.plot(pen=pg.mkPen('r', width=2, style=QtCore.Qt.DashLine), name='Gyro X')
curve_gy = p2.plot(pen=pg.mkPen('g', width=2, style=QtCore.Qt.DashLine), name='Gyro Y')
curve_gz = p2.plot(pen=pg.mkPen('b', width=2, style=QtCore.Qt.DashLine), name='Gyro Z')


# --- UPDATE FUNCTION ---
def update():
    global byte_buffer

    bytes_waiting = ser.in_waiting
    if bytes_waiting > 0:
        # Add all new bytes to our sliding buffer
        byte_buffer.extend(ser.read(bytes_waiting))

        packets_processed = False

        # Process all complete packets in the buffer
        while len(byte_buffer) >= PACKET_SIZE:
            # Look for our sync word (0xAA 0xBB in little endian)
            if byte_buffer[0] == 0xAA and byte_buffer[1] == 0xBB:

                packet_bytes = byte_buffer[:PACKET_SIZE]
                unpacked_data = struct.unpack(PACKET_FORMAT, packet_bytes)

                # unpacked_data[0] is sync word, [1] is hw timestamp, [2:8] are the IMU values
                accel_x.append(float(unpacked_data[2]))
                accel_y.append(float(unpacked_data[3]))
                accel_z.append(float(unpacked_data[4]))
                gyro_x.append(float(unpacked_data[5]))
                gyro_y.append(float(unpacked_data[6]))
                gyro_z.append(float(unpacked_data[7]))

                # Remove the processed packet from the buffer
                del byte_buffer[:PACKET_SIZE]
                packets_processed = True
            else:
                # If sync fails, drop 1 byte to realign the stream
                del byte_buffer[0]

        # Only redraw the UI if we actually parsed new data
        if packets_processed:
            curve_ax.setData(list(accel_x))
            curve_ay.setData(list(accel_y))
            curve_az.setData(list(accel_z))

            curve_gx.setData(list(gyro_x))
            curve_gy.setData(list(gyro_y))
            curve_gz.setData(list(gyro_z))


# --- MAIN LOOP TIMER ---
timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(16)  # 16 milliseconds = ~60 FPS

if __name__ == '__main__':
    print(f"Listening on {SERIAL_PORT}... Close the window to stop.")
    pg.exec()
    ser.close()
    print("Serial port closed.")