from gc import enable

from flask import Flask, render_template, request, jsonify, redirect, Response
from vl6180x_bbb import VL6180X, RANGE_ERRORS
import Adafruit_BBIO.GPIO as GPIO
import Adafruit_BBIO.PWM as PWM
import time
import threading
import json
from pathlib import Path
import subprocess
import re
import urllib.request
import os
import select
import struct
import termios

try:
    import cv2
    import numpy as np
except ImportError:  # detection is optional; install with: sudo apt install python3-opencv
    cv2 = None


LED_PIN_1 = "P9_14"
LED_PIN_2 = "P9_16"
LEDPATH='/sys/class/leds/beaglebone:green:usr3/brightness'
TRIGGERPATH = '/sys/class/leds/beaglebone:green:usr3/trigger'
DELAY_ON = '/sys/class/leds/beaglebone:green:usr3/delay_on'
DELAY_OFF = '/sys/class/leds/beaglebone:green:usr3/delay_off'
PWM_PATH_1 = Path("/sys/class/pwm/pwmchip5/pwm0")
PWM_PATH_2 = Path("/sys/class/pwm/pwmchip5/pwm1")
LED_PIN_3 = "P9_22"
PWM_PATH_3 = Path("/sys/class/pwm/pwmchip3/pwm0")
PERIOD = 1000000  # 1 kHz
TEMP_SENSOR_GPIO = "P8_11"

MODE_MANUAL = "manual"
MODE_AUTO = "auto"
DEFAULT_THRESHOLD_MM = 100   # lights on when something is closer than this
AUTO_OFF_DELAY = 5.0         # seconds lights stay on after the target leaves
AUTO_POLL_INTERVAL = 0.2     # seconds between sensor reads in auto mode
CAMERA_POLL_INTERVAL = 1.0   # seconds between ESP32-CAM captures
CAMERA_MOTION_INTERVAL = 0.25  # seconds between /motion requests over Wi-Fi (serial pushes instead)
CAMERA_TIMEOUT = 5.0         # seconds to wait for the ESP32-CAM to respond
MOTION_STALE_AFTER = 5.0     # ignore the motion state if the ESP32 hasn't reported for this long
LIGHT_SETTLE_TIME = 3.0      # ignore camera motion this long after the lights switch (brightness change)
SERIAL_TAGS = (b"JPG", b"ERR", b"MOT")  # message types on the serial link
# Camera address: "host" / "host:port" for Wi-Fi, or a serial port such as "/dev/ttyS1"
CAMERA_HOST_RE = re.compile(r"^([A-Za-z0-9.\-]+(:\d{1,5})?|/dev/tty(S|USB|ACM)\d+)$")
CAMERA_SERIAL_BAUD = termios.B921600   # must match CAM_SERIAL_BAUD in esp32-cam.ino
CAMERA_MAX_JPEG = 512 * 1024           # reject absurd lengths from a corrupted header
# Header pins that must be switched to UART mode for each BBB serial port (TX, RX)
UART_PINS = {"/dev/ttyS1": ("P9_24", "P9_26"), "/dev/ttyS4": ("P9_13", "P9_11")}
DETECT_WIDTH = 320           # frames are shrunk to this width before detection (BBB is slow)

class LED:
    def __init__(self, id, name, pwm_path, pin):
        self.id = id
        self.name = name
        self.pwm_path = pwm_path
        self.pin = pin
        self.brightness = 50.0
        self.isOn = False
        self.configure()
        self.initPVM()

    def configure(self):
        subprocess.run(
            ["config-pin", self.pin, "pwm"],
            check=True
        )

    def initPVM(self):
        enable = self.pwm_path / "enable"
        period = self.pwm_path / "period"
        duty = self.pwm_path / "duty_cycle"

        current_period = int(period.read_text())

        # Only disable if a period has already been configured
        if current_period > 0 and enable.read_text().strip() == "1":
            enable.write_text("0")

        period.write_text(str(PERIOD))
        duty.write_text("0")

    def turnOn(self):
        print(f"Turning on {self.name} with brightness {self.brightness}%")
        self.brightness = max(0, min(100, self.brightness))
        duty = int(PERIOD * self.brightness / 100)
        (self.pwm_path / "enable").write_text("0")
        (self.pwm_path / "period").write_text(str(PERIOD))
        (self.pwm_path / "duty_cycle").write_text(str(duty))
        (self.pwm_path / "enable").write_text("1")
        self.isOn = True

    def turnOff(self):
        (self.pwm_path / "enable").write_text("0")
        self.isOn = False

    def setBrightness(self, percent):
        percent = max(0, min(100, percent))
        self.brightness = percent
        duty = int(PERIOD * self.brightness / 100)
        (self.pwm_path / "duty_cycle").write_text(str(duty))

class DistanceSensor:
    """VL6180X time-of-flight distance sensor on I2C."""

    def __init__(self, id, name, bus_num=2):
        self.id = id
        self.name = name
        self.bus_num = bus_num
        self.sensor = None
        self.lock = threading.Lock()  # Flask may serve requests concurrently

    def connect(self):
        if self.sensor is None:
            sensor = VL6180X(self.bus_num)
            try:
                sensor.init()
            except Exception:
                sensor.close()
                raise
            self.sensor = sensor

    def read(self):
        with self.lock:
            try:
                self.connect()
                dist, status = self.sensor.range_mm()
            except Exception as e:
                # Drop the connection so the next read retries from scratch
                if self.sensor is not None:
                    self.sensor.close()
                    self.sensor = None
                return {"id": self.id, "name": self.name, "ok": False,
                        "distance_mm": None, "error": str(e)}, 503

        result = {
            "id": self.id,
            "name": self.name,
            "ok": status == 0,
            "distance_mm": dist if status == 0 else None,
        }
        if status != 0:
            result["error"] = RANGE_ERRORS.get(status, f"status {status}")
        return result, 200

def loadFaceDetector():
    """Return an OpenCV face detector, or None if OpenCV or the model file is missing."""
    if cv2 is None:
        return None
    name = "haarcascade_frontalface_default.xml"
    candidates = []
    if hasattr(cv2, "data"):  # pip opencv ships its own copy
        candidates.append(Path(cv2.data.haarcascades) / name)
    candidates += [Path("/usr/share/opencv4/haarcascades") / name,
                   Path("/usr/share/opencv/haarcascades") / name]
    for path in candidates:
        if path.exists():
            detector = cv2.CascadeClassifier(str(path))
            if not detector.empty():
                return detector
    print("Face detection disabled: could not find " + name)
    return None


class SerialPort:
    """Minimal raw serial port using only the standard library (no pyserial needed)."""

    def __init__(self, path, baud):
        self.path = path
        for pin in UART_PINS.get(path, ()):
            subprocess.run(["config-pin", pin, "uart"], check=False)
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        try:
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = 0                                        # iflag: no input processing
            attrs[1] = 0                                        # oflag: no output processing
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # 8N1, no modem control
            attrs[3] = 0                                        # lflag: raw, no echo
            attrs[4] = attrs[5] = baud
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except Exception:
            os.close(self.fd)
            raise

    def close(self):
        os.close(self.fd)

    def discardInput(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def write(self, data):
        while data:
            data = data[os.write(self.fd, data):]

    def waitReadable(self, timeout):
        if timeout <= 0:
            return False
        ready, _, _ = select.select([self.fd], [], [], timeout)
        return bool(ready)

    def readExact(self, count, deadline):
        buf = bytearray()
        while len(buf) < count:
            remaining = deadline - time.time()
            if remaining <= 0:
                raise TimeoutError(f"serial timeout ({len(buf)}/{count} bytes)")
            ready, _, _ = select.select([self.fd], [], [], remaining)
            if ready:
                buf += os.read(self.fd, count - len(buf))
        return bytes(buf)


class Camera:
    """Talks to an ESP32-CAM over Wi-Fi or serial: keeps the latest JPEG, tracks the motion the
    ESP32 reports, and (if OpenCV is installed) looks for faces in each image."""

    def __init__(self):
        self.host = ""
        self.lock = threading.Lock()
        self.frame = None            # latest JPEG bytes
        self.frame_time = None       # time.time() when the frame was captured
        self.error = None
        self.detector = loadFaceDetector()
        self.faces = 0               # faces found in the latest frame
        self.last_person_time = 0.0  # time.time() when a face was last seen
        self.motion = False          # latest motion state reported by the ESP32
        self.motion_level = 0        # share of pixels that changed, per mille
        self.motion_time = None      # time.time() of the latest motion report
        self.last_motion_time = 0.0  # time.time() when motion was last reported
        # Only touched by the camera thread:
        self.serial = None           # open SerialPort
        self.next_capture = 0.0      # time.time() when the next image is due

    # --- helpers shared by both links -------------------------------------------------------

    def detectFaces(self, jpeg):
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None:
            return 0
        height, width = image.shape
        if width > DETECT_WIDTH:
            image = cv2.resize(image, (DETECT_WIDTH, int(height * DETECT_WIDTH / width)))
        image = cv2.equalizeHist(image)
        faces = self.detector.detectMultiScale(image, scaleFactor=1.2, minNeighbors=5, minSize=(24, 24))
        return len(faces)

    def storeFrame(self, host, data):
        if not data.startswith(b"\xff\xd8"):
            raise ValueError("response is not a JPEG image")
        now = time.time()
        faces = self.detectFaces(data) if self.detector is not None else 0
        with self.lock:
            if host == self.host:  # ignore results for an address that was changed mid-fetch
                self.frame = data
                self.frame_time = now
                self.error = None
                self.faces = faces
                if faces > 0:
                    self.last_person_time = now

    def storeMotion(self, host, motion, level):
        now = time.time()
        with self.lock:
            if host == self.host:
                self.motion = motion
                self.motion_level = level
                self.motion_time = now
                if motion:
                    self.last_motion_time = now

    # --- Wi-Fi: poll /motion often, /capture once a second ----------------------------------

    def httpStep(self, host):
        start = time.time()
        try:
            with urllib.request.urlopen(f"http://{host}/motion", timeout=CAMERA_TIMEOUT) as response:
                report = json.loads(response.read())
            self.storeMotion(host, bool(report.get("motion")), int(report.get("level", 0)))
        except Exception:
            pass  # older firmware without /motion; image errors are reported by the capture below
        if start >= self.next_capture:
            self.next_capture = start + CAMERA_POLL_INTERVAL
            with urllib.request.urlopen(f"http://{host}/capture", timeout=CAMERA_TIMEOUT) as response:
                self.storeFrame(host, response.read())
        time.sleep(max(0.0, CAMERA_MOTION_INTERVAL - (time.time() - start)))

    # --- Serial: the ESP32 pushes "MOT" messages by itself; we ask for an image once a second --

    def readSerialMessage(self, port, deadline):
        """Message format: 3-byte tag + uint32 length + payload + uint32 byte-sum (little-endian)."""
        window = b""
        while window not in SERIAL_TAGS:  # skips boot messages or noise before a message
            window = (window + port.readExact(1, deadline))[-3:]
        (length,) = struct.unpack("<I", port.readExact(4, deadline))
        limit = CAMERA_MAX_JPEG if window == b"JPG" else 16
        if length > limit:
            raise ValueError(f"bad {window.decode()} message length {length}")
        payload = port.readExact(length, deadline)
        (checksum,) = struct.unpack("<I", port.readExact(4, deadline))
        if sum(payload) & 0xFFFFFFFF != checksum:
            raise ValueError("checksum mismatch (noisy serial link?)")
        return window, payload

    def handleMotionMessage(self, host, payload):
        if len(payload) != 4:
            raise ValueError("bad MOT message")
        (level,) = struct.unpack_from("<H", payload, 2)
        self.storeMotion(host, payload[0] == 1, level)

    def serialStep(self, host):
        if self.serial is None:
            self.serial = SerialPort(host, CAMERA_SERIAL_BAUD)
            self.serial.discardInput()
        port = self.serial

        if time.time() < self.next_capture:
            # Idle: wait for a motion message until the next image is due
            if port.waitReadable(self.next_capture - time.time()):
                tag, payload = self.readSerialMessage(port, time.time() + CAMERA_TIMEOUT)
                if tag == b"MOT":
                    self.handleMotionMessage(host, payload)
                # A stray JPG/ERR is a late reply to an earlier request that timed out: ignore it
            return

        self.next_capture = time.time() + CAMERA_POLL_INTERVAL
        port.write(b"CAPTURE\n")
        deadline = time.time() + CAMERA_TIMEOUT
        while True:
            tag, payload = self.readSerialMessage(port, deadline)
            if tag == b"MOT":  # motion messages can arrive before the image
                self.handleMotionMessage(host, payload)
            elif tag == b"ERR":
                raise RuntimeError("ESP32 camera capture failed")
            else:
                self.storeFrame(host, payload)
                return

    # --- thread ------------------------------------------------------------------------------

    def setHost(self, host):
        with self.lock:
            if host != self.host:
                self.host = host
                self.frame = None
                self.frame_time = None
                self.error = None
                self.faces = 0
                self.last_person_time = 0.0
                self.motion = False
                self.motion_level = 0
                self.motion_time = None
                self.last_motion_time = 0.0

    def closeSerial(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None

    def run(self):
        while True:
            with self.lock:
                host = self.host
            if self.serial is not None and self.serial.path != host:
                self.closeSerial()
            if not host:
                time.sleep(CAMERA_MOTION_INTERVAL)
                continue
            try:
                if host.startswith("/dev/"):
                    self.serialStep(host)
                else:
                    self.httpStep(host)
            except Exception as e:
                self.closeSerial()  # reopen next time, so a wedged port gets a clean start
                with self.lock:
                    if host == self.host:
                        self.error = str(e)
                time.sleep(1.0)

    def latest(self):
        with self.lock:
            return self.frame

    def motionNow(self):
        """Latest motion state, or False if the ESP32 has gone quiet. Call with the lock held."""
        return (self.motion and self.motion_time is not None
                and time.time() - self.motion_time < MOTION_STALE_AFTER)

    def status(self):
        with self.lock:
            return {
                "host": self.host,
                "ok": self.frame is not None and self.error is None,
                "frame_time": self.frame_time,
                "error": self.error,
                "detection": self.detector is not None,
                "faces": self.faces,
                "motion_reported": self.motion_time is not None,
                "motion": self.motionNow(),
                "motion_level": self.motion_level,
            }

    def personSeenAt(self):
        """When the camera last saw someone: ESP32 motion, or a face if OpenCV is installed."""
        with self.lock:
            return max(self.last_person_time, self.last_motion_time)

app = Flask(__name__)
threadRunning = False
mode = MODE_MANUAL
threshold_mm = DEFAULT_THRESHOLD_MM
camera_detect = False   # in auto mode, also turn lights on when the camera sees someone

SETTINGS_FILE = Path(__file__).with_name("settings.json")

led1 = LED("led1", "LED 1", PWM_PATH_1, LED_PIN_1)
led2 = LED("led2", "LED 2", PWM_PATH_2, LED_PIN_2)
led3 = LED("led3", "LED 3", PWM_PATH_3, LED_PIN_3)

leds = [led1, led2, led3]

distance_sensor = DistanceSensor("vl6180x", "Distance Sensor", bus_num=2)

camera = Camera()

def readTemperature():
    """Read temperature from the TMP36 sensor connected to TEMP_SENSOR_GPIO."""
    try:
        # Use the 'cat' command to read the raw value from the ADC
        result = subprocess.run(
            ["cat", f"/sys/bus/iio/devices/iio:device0/in_voltage{TEMP_SENSOR_GPIO[-2:]}_raw"],
            capture_output=True, text=True, check=True
        )
        raw_value = int(result.stdout.strip())
        # Convert raw ADC value to voltage (assuming 1.8V reference and 12-bit ADC)
        voltage = (raw_value / 4095.0) * 1.8
        # Convert voltage to temperature in Celsius for TMP36
        temperature_c = (voltage - 0.5) * 100.0
        return temperature_c
    except Exception as e:
        print(f"Error reading temperature: {e}")
        return None


def loadSettings():
    global mode, threshold_mm, camera_detect
    try:
        with open(SETTINGS_FILE, "r") as file:
            settings = json.load(file)

        if settings.get("mode") in (MODE_MANUAL, MODE_AUTO):
            mode = settings["mode"]
        if isinstance(settings.get("threshold_mm"), (int, float)):
            threshold_mm = settings["threshold_mm"]
        if isinstance(settings.get("camera_detect"), bool):
            camera_detect = settings["camera_detect"]
        camera_host = settings.get("camera_host")
        if isinstance(camera_host, str) and CAMERA_HOST_RE.match(camera_host):
            camera.setHost(camera_host)

        if isinstance(settings.get("led"), list):
            for setting_led in settings["led"]:
                if "id" in setting_led:
                    for led in leds:
                        if led.id == setting_led["id"] and "brightness" in setting_led:
                            led.brightness = setting_led["brightness"]

        return settings

    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def saveSettings():
    with open(SETTINGS_FILE, "w") as file:
        settings_to_save = {"mode": mode, "threshold_mm": threshold_mm,
                            "camera_host": camera.host, "camera_detect": camera_detect,
                            "led": []}
        for led in leds:
            settings_to_save["led"].append({
                "id": led.id,
                "brightness": led.brightness
            })
        json.dump(settings_to_save, file, indent=4)

loadSettings()

def setBrightness(percent):
    for led in leds:
        led.setBrightness(percent)

def mainThread(led):
    global threadRunning,brightness
    while threadRunning:
        led.turnOn()
        time.sleep(0.5)
        led.turnOff()
        time.sleep(0.5)

def autoThread():
    """Runs forever; only drives the LEDs while in automatic mode."""
    last_seen = 0.0
    lights_changed_at = 0.0
    while True:
        if mode == MODE_AUTO:
            reading, _ = distance_sensor.read()
            now = time.time()
            if reading["ok"] and reading["distance_mm"] < threshold_mm:
                last_seen = now
            if camera_detect:
                # Switching the lights changes what the camera sees, which looks like motion.
                # Ignore the camera briefly afterwards so the lights don't keep themselves on.
                seen = camera.personSeenAt()
                if seen > lights_changed_at + LIGHT_SETTLE_TIME:
                    last_seen = max(last_seen, seen)
            should_be_on = (now - last_seen) < AUTO_OFF_DELAY
            for led in leds:
                if should_be_on and not led.isOn:
                    led.turnOn()
                    lights_changed_at = now
                elif not should_be_on and led.isOn:
                    led.turnOff()
                    lights_changed_at = now
        time.sleep(AUTO_POLL_INTERVAL)

threading.Thread(target=autoThread, daemon=True).start()
threading.Thread(target=camera.run, daemon=True).start()

@app.route("/mode", methods=['POST'])
def handleMode():
    global mode, threshold_mm, threadRunning, camera_detect
    new_mode = request.form.get("mode", mode)
    if new_mode not in (MODE_MANUAL, MODE_AUTO):
        return "Invalid mode", 400
    camera_detect = request.form.get("camera_detect") == "on"
    try:
        threshold_mm = max(0, min(255, int(request.form.get("threshold_mm", threshold_mm))))
    except ValueError:
        return "Invalid threshold", 400
    if new_mode == MODE_AUTO:
        threadRunning = False  # stop any manual flashing
    mode = new_mode
    saveSettings()
    return redirect("/")

@app.route("/sensor", methods=['GET'])
def handleSensor():
    reading, status_code = distance_sensor.read()
    return jsonify(reading), status_code

@app.route("/camera", methods=['POST'])
def handleCameraHost():
    host = request.form.get("camera_host", "").strip()
    if host and not CAMERA_HOST_RE.match(host):
        return "Invalid camera address", 400
    camera.setHost(host)
    saveSettings()
    return redirect("/")

@app.route("/camera/status", methods=['GET'])
def handleCameraStatus():
    return jsonify(camera.status())

@app.route("/camera.jpg", methods=['GET'])
def handleCameraImage():
    frame = camera.latest()
    if frame is None:
        return "No camera image available", 503
    return Response(frame, mimetype="image/jpeg",
                    headers={"Cache-Control": "no-store"})

@app.route("/",methods=['GET','POST'])
def handleRoute():
    global threadRunning, brightness

    if request.method == 'POST':
        print("POST data:", request.form.to_dict(), flush=True)
        led_id = request.form["led_id"]
        brightness = float(request.form.get("brightness", 50.0))
        current_led = None
        for led in leds:
            if led.id == led_id:
                current_led = led
                break
        if current_led is None:
            return "Invalid LED ID", 400

        action = request.form.get("action")
        if mode == MODE_AUTO and action in ("ON", "OFF", "FLASH"):
            return "Switch to manual mode to control lights directly", 409
        if action == "ON":
            threadRunning = False
            current_led.setBrightness(brightness)
            current_led.turnOn()
        elif action == "OFF":
            threadRunning = False
            current_led.setBrightness(brightness)
            current_led.turnOff()

        elif action == "FLASH":
            current_led.setBrightness(brightness)
            threadRunning = True
            flash_thread = threading.Thread(target=mainThread, args=(current_led,))
            flash_thread.start()
        elif action == "brightness":
            current_led.setBrightness(brightness)
            saveSettings()
        else:
            pass # unknown
    return render_template("index.html", leds=leds, mode=mode, threshold_mm=threshold_mm,
                           camera_host=camera.host, camera_detect=camera_detect,
                           detection_available=camera.detector is not None)
