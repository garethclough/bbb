from gc import enable

from flask import Flask, render_template, request, jsonify, redirect, Response
from vl6180x_bbb import VL6180X, RANGE_ERRORS
from collections import deque
from datetime import datetime
import serial
import Adafruit_BBIO.GPIO as GPIO
import Adafruit_BBIO.PWM as PWM
import time
import threading
import json
from pathlib import Path
import subprocess
import atexit
import signal
import sys


DOORWAY_PIN = "P9_14"
DOORWAY_PWM_PATH = Path("/sys/class/pwm/pwmchip5/pwm0")
HALL_PIN = "P9_16"
HALL_PWM_PATH = Path("/sys/class/pwm/pwmchip5/pwm1")
DRIVEWAY_PIN = "P9_22"
DRIVEWAY_PWM_PATH = Path("/sys/class/pwm/pwmchip3/pwm0")
LEDPATH='/sys/class/leds/beaglebone:green:usr3/brightness'
TRIGGERPATH = '/sys/class/leds/beaglebone:green:usr3/trigger'
DELAY_ON = '/sys/class/leds/beaglebone:green:usr3/delay_on'
DELAY_OFF = '/sys/class/leds/beaglebone:green:usr3/delay_off'
PERIOD = 1000000  # 1 kHz

MODE_MANUAL = "manual"
MODE_AUTO = "auto"
DEFAULT_THRESHOLD_MM = 100   # lights on when something is closer than this
DEFAULT_DARK_THRESHOLD = 30  # camera light level (0-255) below which it counts as dark
DEFAULT_MOTION_PERCENT = 5.0  # % of the picture that must change to count as motion
AUTO_OFF_DELAY = 5.0         # seconds lights stay on after the target leaves
AUTO_POLL_INTERVAL = 0.2     # seconds between sensor reads in auto mode
DOORWAY_MOTION_ON_TIME = 30.0  # seconds the doorway light stays on after camera motion
# Switching a light changes the picture, and the camera's auto exposure keeps adjusting
# for several seconds, all of which the camera reports as motion. After any light switches,
# ignore motion until the camera reports a still picture again, or give up waiting after
# MOTION_SETTLE_MAX (e.g. if the scene really is busy).
MOTION_SETTLE_MIN = 1.5   # a still frame must be requested at least this long after the switch
MOTION_SETTLE_MAX = 15.0  # stop ignoring motion after this long regardless
CAMERA_BRIGHTNESS_STALE = 30.0  # seconds without a camera reading before assuming dark

CAMERA_PORT = "/dev/ttyUSB0"
CAMERA_BAUD = 115200         # must match Serial.begin() in esp32-cam.ino
CAMERA_KEEP = 10             # number of recent images held in memory
CAMERA_INTERVAL = 1.0        # seconds between captures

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

class ESP32Camera:
    """ESP32-CAM on USB serial. A background thread keeps capturing images
    (get:image:motion) and holds the most recent ones in memory."""

    TIMEOUT = 10

    def __init__(self, port=CAMERA_PORT, baud=CAMERA_BAUD, keep=CAMERA_KEEP,
                 interval=CAMERA_INTERVAL, motion=True):
        self.port = port
        self.baud = baud
        self.interval = interval
        self.motion = motion
        self.ser = None
        self.images = deque(maxlen=keep)  # newest last: dicts with jpeg, time, motion
        self.last_error = None
        self.last_motion_time = 0.0  # time.time() of the last frame with motion
        self.last_still_time = 0.0   # time.time() a frame without motion was requested
        self.brightness = None       # average brightness 0-255 of the latest frame
        self.brightness_time = 0.0   # time.time() when brightness was last updated
        self.light_average = None    # ESP32's slow night/day light average 0-255 (used for darkness)
        self.light_average_time = 0.0  # time.time() when light_average was last updated
        self.lights_on = lambda: False  # replaced once the LEDs exist; sent to the ESP32
        self.motion_percent = DEFAULT_MOTION_PERCENT  # sent to the ESP32 with every capture
        self.lock = threading.Lock()

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def latest(self):
        """Newest image dict, or None if nothing captured yet."""
        with self.lock:
            return self.images[-1] if self.images else None

    def _connect(self):
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baud
        ser.timeout = self.TIMEOUT
        # On the ESP32-CAM-MB adapter, RTS/DTR drive EN/IO0. Keep them released
        # so opening the port doesn't reset the board or hold it in reset.
        ser.dtr = False
        ser.rts = False
        ser.open()
        time.sleep(2)  # let the board finish booting if it did reset
        ser.reset_input_buffer()
        self.ser = ser

    def _disconnect(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def _readline(self):
        return self.ser.readline().decode("ascii", errors="replace").strip()

    def capture(self):
        """Request one frame. Returns (jpeg_bytes, motion) where motion is a dict
        {"active": bool, "percent": float}, or None when motion reporting is off.
        Raises on failure."""
        ser = self.ser
        ser.reset_input_buffer()
        if self.motion:
            # Send the sensitivity every time: the ESP32 forgets it when it reboots.
            # Its MOTION_SETTINGS reply is skipped by the header loop below.
            ser.write(f"set:motion:{self.motion_percent:.1f}\n".encode())
            # Tell the ESP32 whether our lights are on, so it leaves them out of its
            # night/day light average. Its LIGHTS reply is skipped like MOTION_SETTINGS.
            ser.write(f"set:lights:{1 if self.lights_on() else 0}\n".encode())
            ser.write(b"get:image:motion\n")
        else:
            ser.write(b"get:image\n")
        ser.flush()

        motion = None
        deadline = time.time() + self.TIMEOUT
        while True:
            line = self._readline()
            if line.startswith("IMAGE_START,"):
                break
            if line.startswith("MOTION,"):
                # MOTION,<0|1>,<changed %>,<ms since last motion>
                parts = line.split(",")
                motion = {"active": parts[1] == "1", "percent": float(parts[2])}
                # 5th field (newer sketch): average brightness 0-255, -1 if unknown
                if len(parts) > 4 and int(parts[4]) >= 0:
                    motion["brightness"] = int(parts[4])
                # 6th field: slow night/day light average 0-255, -1 until it has a value
                if len(parts) > 5 and int(parts[5]) >= 0:
                    motion["light_average"] = int(parts[5])
            elif line.startswith("ERROR"):
                raise RuntimeError(f"ESP32 reported {line}")
            if time.time() > deadline:
                raise TimeoutError("No IMAGE_START from ESP32")

        size = int(line.split(",")[1])
        data = bytearray()
        while len(data) < size:
            chunk = ser.read(size - len(data))
            if not chunk:
                raise TimeoutError("Image reception timed out")
            data.extend(chunk)

        # The sketch sends "\nIMAGE_END\r\n" - skip the blank line first
        end_marker = ""
        while not end_marker:
            raw = ser.readline()
            if not raw:
                break
            end_marker = raw.decode("ascii", errors="replace").strip()
        if end_marker != "IMAGE_END":
            raise RuntimeError(f"Unexpected end marker {end_marker!r}")

        return bytes(data), motion

    def _run(self):
        while True:
            start = time.time()
            try:
                if self.ser is None:
                    self._connect()
                jpeg, motion = self.capture()
                with self.lock:
                    self.images.append({"jpeg": jpeg, "time": datetime.now(), "motion": motion})
                if motion and motion["active"]:
                    self.last_motion_time = time.time()
                elif motion:
                    # Use the request time: the frame was taken no earlier than this
                    self.last_still_time = start
                if motion and "brightness" in motion:
                    self.brightness = motion["brightness"]
                    self.brightness_time = time.time()
                if motion and "light_average" in motion:
                    self.light_average = motion["light_average"]
                    self.light_average_time = time.time()
                self.last_error = None
            except serial.SerialException as e:
                # Port missing or unplugged: reconnect on the next pass
                self.last_error = str(e)
                self._disconnect()
                time.sleep(5)
            except Exception as e:
                # Bad frame: drop anything half-received and carry on
                self.last_error = str(e)
                if self.ser is not None:
                    time.sleep(0.2)
                    self.ser.reset_input_buffer()
            time.sleep(max(0.0, self.interval - (time.time() - start)))

app = Flask(__name__)
threadRunning = False
shutting_down = False
mode = MODE_MANUAL
threshold_mm = DEFAULT_THRESHOLD_MM
dark_threshold = DEFAULT_DARK_THRESHOLD
is_dark = None  # True/False, or None while waiting for the first camera light reading
dark_brightness = None  # camera light level used for is_dark (taken with all lights off)
auto_status = {}  # led id -> {"text": why, "off_at": time.time() it turns off or None}; auto mode only

SETTINGS_FILE = Path(__file__).with_name("settings.json")

doorway_led = LED("doorway", "Doorway", DOORWAY_PWM_PATH, DOORWAY_PIN)
hall_led = LED("hall", "Hall", HALL_PWM_PATH, HALL_PIN)
driveway_led = LED("driveway", "Driveway", DRIVEWAY_PWM_PATH, DRIVEWAY_PIN)

# Old IDs that may still be in settings.json from before the rename
LEGACY_LED_IDS = {"led1": "doorway", "led2": "hall", "led3": "driveway"}

leds = [doorway_led, hall_led, driveway_led]

distance_sensor = DistanceSensor("vl6180x", "Distance Sensor", bus_num=2)

camera = ESP32Camera()
camera.lights_on = lambda: any(led.isOn for led in leds)
camera.start()

def loadSettings():
    global mode, threshold_mm, dark_threshold
    try:
        with open(SETTINGS_FILE, "r") as file:
            settings = json.load(file)

        if settings.get("mode") in (MODE_MANUAL, MODE_AUTO):
            mode = settings["mode"]
        if isinstance(settings.get("threshold_mm"), (int, float)):
            threshold_mm = settings["threshold_mm"]
        if isinstance(settings.get("dark_threshold"), (int, float)):
            dark_threshold = settings["dark_threshold"]
        if isinstance(settings.get("motion_percent"), (int, float)):
            camera.motion_percent = settings["motion_percent"]

        if isinstance(settings.get("led"), list):
            for setting_led in settings["led"]:
                if "id" in setting_led:
                    setting_id = LEGACY_LED_IDS.get(setting_led["id"], setting_led["id"])
                    for led in leds:
                        if led.id == setting_id and "brightness" in setting_led:
                            led.brightness = setting_led["brightness"]

        return settings

    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def saveSettings():
    with open(SETTINGS_FILE, "w") as file:
        settings_to_save = {"mode": mode, "threshold_mm": threshold_mm,
                            "dark_threshold": dark_threshold,
                            "motion_percent": camera.motion_percent, "led": []}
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
    while threadRunning and not shutting_down:
        led.turnOn()
        time.sleep(0.5)
        led.turnOff()
        time.sleep(0.5)

def autoThread():
    """Runs forever; only drives the LEDs while in automatic mode.
    Driveway light: on while something is within threshold_mm of the distance sensor.
    Doorway and Hall lights: on for DOORWAY_MOTION_ON_TIME after the camera sees motion.
    Lights are only on while it's dark. Darkness uses the ESP32's slow night/day light
    average, read while all lights are off, so the lights' own glow can't change it (the
    ESP32 also leaves lit frames out of the average). A new dark_threshold from the web
    page takes effect immediately."""
    global is_dark, dark_brightness, auto_status
    start_time = time.time()
    last_seen = 0.0
    last_real_motion = 0.0
    # Treat startup like a light switch: the camera may still be adjusting (or rebooting),
    # so wait for a still picture before trusting motion or light readings.
    last_switch = start_time  # when a light last switched
    settling = True           # True while the picture is still changing after a switch
    settled_at = start_time   # only motion and light readings after this count
    while True:
        now = time.time()

        # After a switch, wait for a still frame (or MOTION_SETTLE_MAX) before trusting motion
        if settling and (camera.last_still_time > last_switch + MOTION_SETTLE_MIN
                         or now - last_switch > MOTION_SETTLE_MAX):
            settling = False
            settled_at = now

        # Darkness, from the ESP32's light average. Our own lights brighten the picture, so
        # only take a new reading while all lights are off and the picture has settled.
        if (not any(led.isOn for led in leds) and not settling
                and camera.light_average is not None and camera.light_average_time > settled_at):
            dark_brightness = camera.light_average
        camera_silent = now - camera.brightness_time > CAMERA_BRIGHTNESS_STALE
        if camera_silent and now - start_time > CAMERA_BRIGHTNESS_STALE:
            is_dark = True  # no camera readings: assume dark so the distance sensor still works
        elif dark_brightness is None:
            is_dark = None  # waiting for the first reading
        else:
            is_dark = dark_brightness < dark_threshold  # current threshold, applies immediately

        if mode == MODE_AUTO and not shutting_down:
            reading, _ = distance_sensor.read()
            now = time.time()
            in_range = reading["ok"] and reading["distance_mm"] < threshold_mm
            if in_range:
                last_seen = now
            distance_on = (now - last_seen) < AUTO_OFF_DELAY

            # Motion starts the Doorway/Hall timer, but doesn't extend it while they're on:
            # they stay on for DOORWAY_MOTION_ON_TIME from the first motion, then go off.
            motion_lights_on = doorway_led.isOn or hall_led.isOn
            if not settling and not motion_lights_on and camera.last_motion_time > settled_at:
                last_real_motion = camera.last_motion_time
            motion_on = (now - last_real_motion) < DOORWAY_MOTION_ON_TIME

            statuses = {}
            for led in leds:
                if led is driveway_led:
                    triggered = distance_on
                    duration = AUTO_OFF_DELAY
                    if in_range:
                        reason, off_at = f"Object in range ({reading['distance_mm']} mm)", None
                    else:
                        reason, off_at = "Object gone", last_seen + AUTO_OFF_DELAY
                    waiting = "Waiting for an object"
                else:
                    triggered = motion_on  # Doorway and Hall
                    duration = DOORWAY_MOTION_ON_TIME
                    reason, off_at = "Motion seen", last_real_motion + DOORWAY_MOTION_ON_TIME
                    waiting = "Waiting for motion"
                should_be_on = triggered and is_dark is True
                if should_be_on != led.isOn:
                    if should_be_on:
                        led.turnOn()
                    else:
                        led.turnOff()
                    last_switch = time.time()
                    settling = True

                if should_be_on:
                    statuses[led.id] = {"text": reason, "off_at": off_at, "duration": duration}
                elif triggered and is_dark is None:
                    statuses[led.id] = {"text": "Triggered, waiting for a light reading", "off_at": None, "duration": None}
                elif triggered:
                    statuses[led.id] = {"text": "Triggered, but it's light", "off_at": None, "duration": None}
                else:
                    statuses[led.id] = {"text": waiting, "off_at": None, "duration": None}
            auto_status = statuses
        else:
            auto_status = {}
        time.sleep(AUTO_POLL_INTERVAL)

threading.Thread(target=autoThread, daemon=True).start()

def shutdown():
    """Turn every light off when the program exits."""
    global shutting_down, threadRunning
    if shutting_down:
        return
    shutting_down = True   # stops the auto and flash threads switching lights back on
    threadRunning = False
    time.sleep(AUTO_POLL_INTERVAL + 0.1)  # let a pass already in progress finish
    for led in leds:
        try:
            led.turnOff()
        except Exception as e:
            print(f"Could not turn off {led.name}: {e}", flush=True)
    print("All lights off", flush=True)

def handleExitSignal(signum, frame):
    sys.exit(0)  # raises SystemExit, so the atexit handler below runs

atexit.register(shutdown)  # normal exit and Ctrl+C
try:
    signal.signal(signal.SIGTERM, handleExitSignal)  # kill / systemctl stop
    signal.signal(signal.SIGHUP, handleExitSignal)   # SSH window closed
except ValueError:
    pass  # not in the main thread (e.g. some reloaders); atexit still covers Ctrl+C

@app.route("/mode", methods=['POST'])
def handleMode():
    global mode, threshold_mm, dark_threshold, threadRunning
    new_mode = request.form.get("mode", mode)
    if new_mode not in (MODE_MANUAL, MODE_AUTO):
        return "Invalid mode", 400
    try:
        threshold_mm = max(0, min(255, int(request.form.get("threshold_mm", threshold_mm))))
        dark_threshold = max(0, min(255, int(request.form.get("dark_threshold", dark_threshold))))
        camera.motion_percent = max(1.0, min(50.0, float(request.form.get("motion_percent",
                                                                          camera.motion_percent))))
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

def autoStatusFor(led):
    """What automatic mode is doing with this light, or None in manual mode."""
    status = auto_status.get(led.id)
    if status is None:
        return None
    remaining = None
    if status["off_at"] is not None:
        remaining = max(0, round(status["off_at"] - time.time()))
    return {"text": status["text"], "remaining_s": remaining, "duration_s": status["duration"]}

@app.route("/status", methods=['GET'])
def handleStatus():
    """Current mode and LED states, polled by the web page."""
    return jsonify({
        "mode": mode,
        "threshold_mm": threshold_mm,
        "dark_threshold": dark_threshold,
        "motion_percent": camera.motion_percent,
        "brightness": camera.brightness,
        "light_average": camera.light_average,
        "is_dark": is_dark,
        "dark_brightness": dark_brightness,
        "flashing": threadRunning,
        "leds": [
            {"id": led.id, "name": led.name, "brightness": led.brightness, "on": led.isOn,
             "auto": autoStatusFor(led)}
            for led in leds
        ],
    })

@app.route("/camera/latest", methods=['GET'])
def handleCameraLatest():
    image = camera.latest()
    if image is None:
        return jsonify({"ok": False, "error": camera.last_error or "No image captured yet"}), 503
    response = Response(image["jpeg"], mimetype="image/jpeg")
    response.headers["Cache-Control"] = "no-store"
    response.headers["X-Captured-At"] = image["time"].isoformat()
    if image["motion"] is not None:
        response.headers["X-Motion"] = "1" if image["motion"]["active"] else "0"
        response.headers["X-Motion-Percent"] = f'{image["motion"]["percent"]:.1f}'
        if "brightness" in image["motion"]:
            response.headers["X-Brightness"] = str(image["motion"]["brightness"])
        if "light_average" in image["motion"]:
            response.headers["X-Light-Average"] = str(image["motion"]["light_average"])
    return response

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
                           dark_threshold=dark_threshold, motion_percent=camera.motion_percent)
