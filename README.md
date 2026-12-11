# Control House

House lighting controller on a BeagleBone Black (BBB). It drives three LED lights
(Doorway, Hall, Driveway), reads a VL6180X distance sensor and an ESP32-CAM camera
(motion and light level), and serves a web page to control and monitor everything.

## Hardware and wiring

All BBB I/O pins are **3.3 V only**: never connect 5 V to a signal pin.

| Device | Device pin | BBB pin | Notes |
|---|---|---|---|
| Doorway LED | + (via ~330 Ω resistor) | **P9_14** | PWM |
| Hall LED | + (via ~330 Ω resistor) | **P9_16** | PWM |
| Driveway LED | + (via ~330 Ω resistor) | **P9_22** | PWM |
| All LEDs | − | **P9_1** / **P9_2** (GND) | |
| VL6180X distance sensor | VIN | **P9_3** (3.3 V) | |
| | GND | **P9_1** (GND) | |
| | SCL | **P9_19** | I2C bus 2, address 0x29 |
| | SDA | **P9_20** | |
| ESP32-CAM (on ESP32-CAM-MB board) | USB | BBB **USB-A host port** | Appears as `/dev/ttyUSB0` |

Finding the pins: with the Ethernet socket at the top, **P9** is the left-hand header.
Pins 1 and 2 are at the Ethernet end; odd numbers are in one row, even in the other.

```
        Ethernet end
P9:   1 GND    2 GND
      3 3.3V   4 3.3V
      ...
     13       14 Doorway LED
     15       16 Hall LED
     17       18
     19 SCL   20 SDA        (VL6180X)
     21       22 Driveway LED
```

Notes:

- **LED current:** BBB pins can only supply a few mA. For anything brighter than a
  small LED, drive a logic-level MOSFET (e.g. IRLZ44N) from the pin and power the
  lights from their own supply, with its GND joined to the BBB GND.
- **PWM setup:** the app sets the LED pins to PWM mode (`config-pin`) when it starts.
- **Check the distance sensor:** `i2cdetect -y -r 2` should show `29`.
- **Power:** the ESP32-CAM can draw 300 mA+. Power the BBB from a 5 V 2 A supply on
  the barrel jack, not from a PC USB port, or the camera may brown out
  (it reports `BOOT,BROWNOUT`).
- **Grounds:** join all grounds together (BBB, sensor, LEDs, any separate light supply).

## Getting on the BBB

Connect the BBB to your PC with its mini-USB cable. It appears as a network device at
**192.168.7.2**.

```
ssh debian@192.168.7.2
```

Log in as `debian` with the board's default password, then change it with `passwd`.

The app lives in `~/gareth`. To copy files over from your PC:

```
scp control-house.py vl6180x_bbb.py debian@192.168.7.2:~/gareth/
scp templates/index.html debian@192.168.7.2:~/gareth/templates/
scp -r static debian@192.168.7.2:~/gareth/
```

Python packages needed on the BBB, if they aren't already installed:

```
sudo apt install python3-flask python3-serial
sudo pip3 install Adafruit_BBIO
```

If you get "Permission denied" on `/dev/ttyUSB0`, run
`sudo usermod -aG dialout debian`, then log out and back in.

## Flashing the ESP32-CAM

1. Open `esp32-cam/esp32-cam.ino` in the Arduino IDE.
2. Select the board package **esp32 by Espressif, version 2.0.17**, and the board
   **AI Thinker ESP32-CAM**.
3. Connect the ESP32-CAM-MB board to your PC by USB and upload.
4. Plug it back into the BBB's USB-A port.

The board on this project has an **OV3660** camera (`get:camera` shows which one yours has).
The sketch also supports the OV2640 and OV5640.

## Launching

On the BBB:

```
cd ~/gareth
python -m flask --app control-house run --host=0.0.0.0
```

Then open **http://192.168.7.2:5000** in a browser on your PC.

Stop it with **Ctrl+C**. All lights are turned off when the app exits, including when
it is killed or the SSH window is closed (but not on `kill -9` or power loss).

Only one program can use the camera's serial port at a time, so stop the app before
using the Arduino serial monitor or the test scripts with the ESP32.

## The web page

- **Camera:** live picture (updated every second), with Dark/Light, light level and
  motion badges. Pause stops updates.
- **Mode:** Manual or Automatic, the distance threshold, the darkness threshold and
  the motion sensitivity slider.
  Changes save immediately to `settings.json`.
- **Distance:** current VL6180X reading; turns green when inside the threshold.
- **Lights:** On / Off / Flash and brightness for each light. On/Off/Flash are
  disabled in Automatic mode, where each card instead shows what automatic mode is
  doing ("Motion seen", "Object in range", "Triggered, but it's light", ...) with an
  "Off in N s" countdown and bar while a timer is running.

### Automatic mode

Lights are only on while it is dark (camera light level below the darkness threshold).
The light level used is the last one taken with all lights off, so the lights' own glow
can't change it, but a new threshold from the web page applies immediately. The
Dark/Light badge shows the comparison, e.g. `Dark (10 < 30)`. At startup the app waits
for a still picture and a light reading before switching anything on.

| Light | Turned on by | Turns off |
|---|---|---|
| Driveway | Something closer than the distance threshold | 5 s after it moves away |
| Doorway | Camera motion | 30 s after the motion that turned it on |
| Hall | Camera motion (with Doorway) | 30 s after the motion that turned it on |

Motion seen while Doorway/Hall are already on doesn't extend their 30 s, so they can't
be held on forever by noise in the picture. If someone is still there when they go off,
the next motion (once the picture settles) turns them on again.

Switching a light changes the picture, and the camera's auto exposure keeps adjusting for
several seconds, all of which looks like motion. So after any light switches, camera motion
is ignored until the camera reports a still picture again (at most 15 s). Otherwise the
lights would retrigger themselves. If the camera stops
sending readings for 30 s, the app assumes it is dark so the distance sensor still works.

### Settings to tune

| Where | Setting | Default | Meaning |
|---|---|---|---|
| Web page | Distance threshold | 100 mm | Driveway light on when closer than this (max 255) |
| Web page | Darkness threshold | 30 | Dark when the camera light level is below this |
| Web page | Motion slider | 5 % | Share of the picture that must change to count as motion (1–50 %) |
| `control-house.py` | `AUTO_OFF_DELAY` | 5 s | Driveway light off delay |
| `control-house.py` | `DOORWAY_MOTION_ON_TIME` | 30 s | Doorway/Hall on time after motion |
| `control-house.py` | `MOTION_SETTLE_MAX` | 15 s | Longest to ignore motion after a light switches |
| `esp32-cam.ino` | `MOTION_PIXEL_THRESHOLD` | 25 | Brightness change for a pixel to count as changed (startup default; `set:motion` can change it) |
| `esp32-cam.ino` | `LIGHT_EV_MIN` / `LIGHT_EV_MAX` | -14 / -4 | Calibration of the 0–255 light level |

### HTTP routes

| Route | Returns |
|---|---|
| `GET /` | The web page |
| `GET /status` | JSON: mode, thresholds, light level, dark or not, each light's state |
| `GET /sensor` | JSON: VL6180X distance reading |
| `GET /camera/latest` | Latest JPEG, with `X-Captured-At`, `X-Motion`, `X-Motion-Percent` and `X-Brightness` headers |
| `POST /mode` | Set `mode`, `threshold_mm`, `dark_threshold`, `motion_percent` |
| `POST /` | Light action: `led_id`, `action` (ON/OFF/FLASH/brightness), `brightness` |

## ESP32-CAM serial commands

Serial: **115200 baud**, each command ends with a newline. In the Arduino serial
monitor, set the line ending to "New Line".

| Command | Response |
|---|---|
| `get:camera` | Camera status: sensor model, exposure and gain, resolution |
| `get:image` | `IMAGE_START,<len>`, then `<len>` bytes of JPEG, then a blank line and `IMAGE_END` |
| `get:motion` | `MOTION,<0\|1>,<changed %>,<ms since last motion or -1>,<light level 0-255>` |
| `get:image:motion` | The `MOTION` line, then an image as for `get:image` |
| `get:brightness` | `BRIGHTNESS,<light level>,<pixel average>,<exposure>,<gain>` |
| `set:motion:<percent>[,<pixel>]` | Motion sensitivity: % of the picture that must change (0.1–100), optionally how much a pixel must change (1–255). Replies `MOTION_SETTINGS,<percent>,<pixel>`. Not saved on the ESP32; the BBB app re-sends it before every capture. |
| `reset` | `RESETTING`, then the board reboots (`BOOT,SOFTWARE`) |
| `test:watchdog` | `HANGING,...`; the watchdog should reboot it within 10 s (`BOOT,TASK_WATCHDOG`) |

Other messages:

- `BOOT,<reason>` on every start: `POWER_ON`, `SOFTWARE`, `TASK_WATCHDOG`, `BROWNOUT`, `PANIC`, ...
- `ERROR,CAMERA_CAPTURE_FAILED` when a capture fails.
- `ERROR,CAMERA_STUCK_RESTARTING` after 5 failures in a row, just before it reboots.

Details:

- **Motion:** each frame is shrunk to 40×30 and compared with the previous one, about
  5 times a second. Each frame is smoothed (3×3 average) so grainy noise in the dark
  doesn't count, and its average brightness is taken away first, so the whole
  picture brightening or darkening (auto exposure, flicker) doesn't count. A change must
  pass the threshold in 2 comparisons in a row (`MOTION_CONFIRM_FRAMES`). Motion stays
  reported for 2 s after the last change, and while it does, the `MOTION` line gives the
  highest % in that time.
- **Light level:** worked out from the camera's exposure × gain, because auto exposure
  keeps the picture itself roughly the same brightness. Use `get:brightness` to see the
  raw values when tuning.
- **Watchdog:** the board reboots if its main loop stops for 10 s.

## Files

| File | Purpose |
|---|---|
| `control-house.py` | Flask app: lights, distance sensor, camera, automatic mode, web routes |
| `vl6180x_bbb.py` | VL6180X I2C driver (standard library only) |
| `templates/index.html` | Web page (Bootstrap 5) |
| `static/bootstrap.min.css` | Bootstrap, served locally so the page works offline |
| `esp32-cam/esp32-cam.ino` | ESP32-CAM sketch |
| `esp-cam-bbb.py` | BBB: save the last N camera images to `esp32-images/` |
| `esp-cam-windows.py` | PC: live camera feed window over serial (needs `opencv-python`) |
| `esp32-comm-test.py` | PC: minimal serial test |
| `vl6180x-test.py` | BBB: VL6180X diagnostic |
