"""Live feed from the ESP32-CAM over USB serial (uses the sketch's get:image command).

Needs:  pip install pyserial opencv-python

Keys in the feed window:  q / Esc = quit,  s = save the current frame
"""
import serial
import time
from datetime import datetime

import cv2
import numpy as np

# Configuration
PORT = "COM9"       # Change to your ESP32 COM port
BAUD_RATE = 115200  # must match Serial.begin() in the sketch
TIMEOUT = 10
WINDOW = "ESP32-CAM"
MOTION_DETECTION = True  # ask the ESP32 whether it sees movement


def open_serial():
    ser = serial.Serial()
    ser.port = PORT
    ser.baudrate = BAUD_RATE
    ser.timeout = TIMEOUT
    # On the ESP32-CAM-MB adapter, RTS/DTR drive EN/IO0. pyserial asserts
    # them on open by default, which resets the board or holds it in reset.
    # Release them (as the Arduino IDE serial monitor does).
    ser.dtr = False
    ser.rts = False
    ser.open()

    # Give the board time to finish booting if it did reset
    time.sleep(2)
    ser.reset_input_buffer()
    return ser


def get_image(ser):
    """Request one frame. Returns (jpeg_bytes, motion), or (None, None) on failure.
    motion is True/False, or None when motion detection is off."""
    motion = None
    ser.reset_input_buffer()
    ser.write(b"get:image:motion\n" if MOTION_DETECTION else b"get:image\n")
    ser.flush()

    # Wait for image header, skipping any other text (boot messages etc.)
    deadline = time.time() + TIMEOUT
    while True:
        raw = ser.readline()
        if not raw:
            print("No response from ESP32")
            return None, None
        header = raw.decode("ascii", errors="replace").strip()
        if header.startswith("IMAGE_START,"):
            break
        if header.startswith("MOTION,"):
            # MOTION,<0|1>,<changed %>,<ms since last motion>
            motion = header.split(",")[1] == "1"
            continue
        if header.startswith("ERROR"):
            print("ESP32 reported:", header)
            return None, None
        if header:
            print("Ignoring:", header)
        if time.time() > deadline:
            print("Timed out waiting for IMAGE_START")
            return None, None

    image_size = int(header.split(",")[1])

    # Read exactly the JPEG data length
    image_data = bytearray()
    while len(image_data) < image_size:
        chunk = ser.read(image_size - len(image_data))
        if not chunk:
            print("Image reception timed out")
            return None, None
        image_data.extend(chunk)

    # Read completion marker. The sketch sends "\nIMAGE_END\r\n", so the
    # first line after the JPEG is blank - skip blank lines.
    end_marker = ""
    while not end_marker:
        raw = ser.readline()
        if not raw:
            break
        end_marker = raw.decode("ascii", errors="replace").strip()

    if end_marker != "IMAGE_END":
        print("Unexpected end marker:", repr(end_marker))
        return None, None

    return bytes(image_data), motion


def save_image(image_data):
    filename = datetime.now().strftime("esp32_%Y%m%d_%H%M%S.jpg")
    with open(filename, "wb") as f:
        f.write(image_data)
    print(f"Image saved: {filename} ({len(image_data)} bytes)")


def run_feed():
    try:
        ser = open_serial()
    except serial.SerialException as e:
        print("Serial error:", e)
        return

    print("Feed running. In the window: q/Esc = quit, s = save frame")
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    last_jpeg = None
    last_time = time.time()

    try:
        while True:
            jpeg, motion = get_image(ser)

            if jpeg is not None:
                frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    print("Received corrupt JPEG, skipping")
                else:
                    last_jpeg = jpeg
                    now = time.time()
                    fps = 1.0 / (now - last_time) if now > last_time else 0
                    last_time = now
                    label = f"{fps:.1f} fps  {len(jpeg) // 1024} KB"
                    if motion is not None:
                        label += "  MOTION" if motion else "  no motion"
                    cv2.putText(frame, label,
                                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                (0, 255, 0), 2)
                    cv2.imshow(WINDOW, frame)
            else:
                # Drop anything half-received so the next request starts clean
                time.sleep(0.2)
                ser.reset_input_buffer()

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s") and last_jpeg:
                save_image(last_jpeg)
            # Window closed with the X button
            if last_jpeg and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break

    except serial.SerialException as e:
        print("Serial error:", e)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    run_feed()
