#!/usr/bin/env python3
"""Capture images from the ESP32-CAM over USB serial on the BeagleBone,
keeping only the most recent N (default 10) on disk.

Needs pyserial:  sudo apt install python3-serial

Examples:
    python3 esp32-cam-bbb.py                     # keep last 10 in ./esp32-images, 1 s apart
    python3 esp32-cam-bbb.py --keep 20 --interval 5
    python3 esp32-cam-bbb.py --faces             # boxes drawn round detected faces
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
except ImportError:
    sys.exit("pyserial not installed: sudo apt install python3-serial")

PORT = "/dev/ttyUSB0"
BAUD_RATE = 115200  # must match Serial.begin() in the sketch
TIMEOUT = 10
IMAGE_DIR = Path(__file__).with_name("esp32-images")


def open_serial(port=PORT, baud=BAUD_RATE):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = TIMEOUT
    # On the ESP32-CAM-MB adapter, RTS/DTR drive EN/IO0. Keep them released so
    # opening the port doesn't reset the board or hold it in reset.
    ser.dtr = False
    ser.rts = False
    ser.open()
    time.sleep(2)  # let the board finish booting if it did reset
    ser.reset_input_buffer()
    return ser


def get_image(ser, faces=False):
    """Request one frame. Returns (jpeg_bytes, face_count) or (None, None).
    face_count is None unless faces=True."""
    face_count = None
    ser.reset_input_buffer()
    ser.write(b"get:image:faces\n" if faces else b"get:image\n")
    ser.flush()

    # Wait for the header, skipping other text
    deadline = time.time() + TIMEOUT
    while True:
        raw = ser.readline()
        if not raw:
            print("No response from ESP32")
            return None, None
        line = raw.decode("ascii", errors="replace").strip()
        if line.startswith("IMAGE_START,"):
            break
        if line.startswith("FACES,"):
            face_count = int(line.split(",")[1])
        elif line.startswith("ERROR"):
            print("ESP32 reported:", line)
            return None, None
        if time.time() > deadline:
            print("Timed out waiting for IMAGE_START")
            return None, None

    size = int(line.split(",")[1])
    data = bytearray()
    while len(data) < size:
        chunk = ser.read(size - len(data))
        if not chunk:
            print("Image reception timed out")
            return None, None
        data.extend(chunk)

    # The sketch sends "\nIMAGE_END\r\n" - skip the blank line first
    end_marker = ""
    while not end_marker:
        raw = ser.readline()
        if not raw:
            break
        end_marker = raw.decode("ascii", errors="replace").strip()
    if end_marker != "IMAGE_END":
        print("Unexpected end marker:", repr(end_marker))
        return None, None

    return bytes(data), face_count


def prune_images(image_dir, keep):
    """Delete all but the newest `keep` images. Filenames sort by time."""
    images = sorted(image_dir.glob("esp32_*.jpg"))
    for old in images[:-keep] if keep > 0 else images:
        old.unlink()


def save_last_images(keep=10, interval=1.0, image_dir=IMAGE_DIR, port=PORT, faces=False):
    """Capture images continuously, keeping only the newest `keep` in image_dir.
    Runs until Ctrl+C."""
    image_dir = Path(image_dir)
    image_dir.mkdir(parents=True, exist_ok=True)
    prune_images(image_dir, keep)

    ser = open_serial(port)
    print(f"Saving the last {keep} images to {image_dir}. Ctrl+C to stop.")
    try:
        while True:
            start = time.time()
            jpeg, face_count = get_image(ser, faces=faces)
            if jpeg is not None:
                # Microseconds in the name keep files unique and in time order
                name = datetime.now().strftime("esp32_%Y%m%d_%H%M%S_%f.jpg")
                (image_dir / name).write_bytes(jpeg)
                prune_images(image_dir, keep)
                info = f" faces={face_count}" if face_count is not None else ""
                print(f"Saved {name} ({len(jpeg)} bytes){info}")
            else:
                time.sleep(0.2)
                ser.reset_input_buffer()  # drop any half-received frame
            # Wait out the rest of the interval
            time.sleep(max(0.0, interval - (time.time() - start)))
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


def main():
    ap = argparse.ArgumentParser(description="Keep the last N ESP32-CAM images")
    ap.add_argument("--keep", type=int, default=10, help="number of images to keep (default 10)")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between captures (default 1)")
    ap.add_argument("--dir", default=str(IMAGE_DIR), help="folder to save images in")
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--faces", action="store_true", help="use face detection (boxes drawn on images)")
    args = ap.parse_args()

    try:
        save_last_images(args.keep, args.interval, args.dir, args.port, args.faces)
    except serial.SerialException as e:
        sys.exit(f"Serial error: {e}")


if __name__ == "__main__":
    main()
