import serial
import time

ser = serial.Serial("COM9", 115200, timeout=5)

time.sleep(2)

print("Sending command...")
ser.write(b"get:image\n")

time.sleep(1)

response = ser.read(200)

print("Raw response:", repr(response))

ser.close()