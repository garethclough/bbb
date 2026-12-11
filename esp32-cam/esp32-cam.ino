/*
*  Board: esp32 2.0.17
*  Use Board: AI Thinker ESP32-CAM
*
*  Serial: 115200
*
*  Serial commands:
*    get:camera        camera status
*    get:image         JPEG:  IMAGE_START,<len>\n <jpeg> \nIMAGE_END
*    get:motion        MOTION,<0|1>,<changed %>,<ms since last motion or -1>,<light level 0-255>
*    get:brightness    BRIGHTNESS,<light level 0-255>,<pixel average 0-255>,<exposure>,<gain>
*                      light level allows for auto exposure; -1 = not available yet
*    get:image:motion  MOTION line, then a JPEG (same format as get:image)
*    set:motion:<percent>[,<pixel>]
*                      motion sensitivity: % of the picture that must change (0.1-100), and
*                      optionally how much a pixel must change (1-255). Not saved: resets on reboot.
*                      Replies MOTION_SETTINGS,<percent>,<pixel>
*    reset            reboot now (prints RESETTING, then BOOT,SOFTWARE after restart)
*    test:watchdog     hang on purpose; the watchdog should reboot it (BOOT,TASK_WATCHDOG)
*
*  On every start the board prints BOOT,<reason>, e.g. POWER_ON, SOFTWARE, TASK_WATCHDOG.
*/


#include "esp_camera.h"
#include "img_converters.h"
#include "esp_task_wdt.h"

// Watchdog: reboot if loop() stops running for this long, or the camera keeps failing
#define WDT_TIMEOUT_S          10
#define MAX_CAPTURE_FAILURES   5     // consecutive failed captures before rebooting

// Motion detection: frames are decoded at 1/8 scale (QVGA -> 40x30) and compared
#define MOTION_CHECK_MS        200   // how often to compare frames
#define MOTION_PIXEL_THRESHOLD 25    // default: brightness change (0-255) for a pixel to count as changed
#define MOTION_PERCENT         5.0   // default: % of pixels that must change to count as motion
#define MOTION_HOLD_MS         2000  // report motion for this long after the last change
#define MOTION_CONFIRM_FRAMES  2     // comparisons in a row over the threshold before it counts

// Light level: -log2(exposure x gain), mapped to 0-255.
// Auto exposure keeps the picture roughly the same brightness, so pixel brightness says
// little about the scene (covering the lens even raised it, as gain amplified noise).
// How hard the camera is compensating - exposure x gain - is the real measure.
// Calibrated on this board's OV3660 (exposure maxes out at 784 lines at QVGA):
//   covered 784 x 15.5 -> ~10,  lit room 784 x 4.75 -> ~54,  bright 686 x 1.06 -> ~114
// Tune these from the raw values that get:brightness prints.
#define LIGHT_EV_MIN          -14.0f // value shown as light level 0 (pitch dark / covered)
#define LIGHT_EV_MAX           -4.0f // value shown as light level 255 (direct sunlight)
// Average light level, for telling night from day. Slow-moving, so people walking past or
// a car's headlights don't flip it. Frames are skipped while there's motion, while the
// BeagleBone's lights are on (it sends set:lights:<0|1>) and for LIGHT_SETTLE_MS after they
// go off, so our own lights never count as daylight.
#define AVERAGE_LIGHT_LEVELS      200     // averaging span in frames (~40 s at one frame per 200 ms)
#define LIGHT_LEVEL_OUTLIERS       20     // skip frames this far or more from the average...
#define LIGHT_RESYNC_MS        10000     // ...unless they stay on the same side this long
#define LIGHT_SETTLE_MS         10000     // after the BeagleBone's lights go off, wait for auto exposure
#define LIGHTS_REPORT_MS        10000     // set:lights expires after this long without a repeat

// AI Thinker ESP32-CAM pin configuration
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

bool cameraReady = false;
int captureFailures = 0;
int averageLightLevel = -1;        // 0-255, -1 = not available yet
float averageLight = -1;           // unrounded average behind averageLightLevel
bool bbbLightsOn = false;          // last set:lights value
unsigned long bbbLightsReportMs = 0;  // when set:lights was last received
unsigned long bbbLightsOffMs = 0;     // when the BeagleBone's lights last went off
unsigned long lightOutlierSinceMs = 0; // start of the current run of outlier frames, 0 = none
int lightOutlierSign = 0;             // +1 brighter / -1 darker than the average

// esp_camera_fb_get() wrapper: reboots after MAX_CAPTURE_FAILURES failures in a row,
// since a stuck camera usually needs a full restart to recover.
camera_fb_t *grabFrame() {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
        captureFailures = 0;
        return fb;
    }
    if (++captureFailures >= MAX_CAPTURE_FAILURES) {
        Serial.println("ERROR,CAMERA_STUCK_RESTARTING");
        Serial.flush();
        ESP.restart();
    }
    return nullptr;
}

const char *resetReasonName(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:  return "POWER_ON";
        case ESP_RST_SW:       return "SOFTWARE";   // ESP.restart(), e.g. camera stuck
        case ESP_RST_PANIC:    return "PANIC";
        case ESP_RST_INT_WDT:  return "INTERRUPT_WATCHDOG";
        case ESP_RST_TASK_WDT: return "TASK_WATCHDOG";
        case ESP_RST_WDT:      return "OTHER_WATCHDOG";
        case ESP_RST_BROWNOUT: return "BROWNOUT";
        case ESP_RST_EXT:      return "EXTERNAL";
        default:               return "OTHER";
    }
}

void startWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
    // esp32 core 3.x
    esp_task_wdt_config_t wdtConfig = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    esp_task_wdt_reconfigure(&wdtConfig);
#else
    // esp32 core 2.x
    esp_task_wdt_init(WDT_TIMEOUT_S, true);  // true = reboot when it fires
#endif
    esp_task_wdt_add(NULL);  // watch the loop() task
}

void getImage() {
    camera_fb_t *fb = grabFrame();

    if (!fb) {
        Serial.println("ERROR,CAMERA_CAPTURE_FAILED");
        return;
    }

    // Send image header with JPEG size
    Serial.printf("IMAGE_START,%u\n", fb->len);

    // Send JPEG binary data
    Serial.write(fb->buf, fb->len);

    // Send completion marker
    Serial.println("\nIMAGE_END");

    // Release camera frame buffer
    esp_camera_fb_return(fb);
}

// ---------- Motion detection ----------

#define MOTION_MAX_PIXELS (80 * 60)  // enough for VGA at 1/8 scale

uint8_t prevFrame[MOTION_MAX_PIXELS];
uint8_t rgb565Buf[MOTION_MAX_PIXELS * 2];
size_t prevPixels = 0;               // 0 = no reference frame yet
float lastChangedPercent = 0;
float motionPercentThreshold = MOTION_PERCENT;     // changed by set:motion
int motionPixelThreshold = MOTION_PIXEL_THRESHOLD; // changed by set:motion
int lastBrightness = -1;             // light level 0-255 of the last frame, -1 = none yet
int lastPixelAverage = -1;           // raw average pixel brightness 0-255
int lastExposure = -1;               // sensor exposure (lines), -1 = couldn't read
float lastGain = -1;                 // sensor analogue gain (x), -1 = couldn't read

const char *exposureError = "not read yet";  // why the last exposure read failed (get:camera)

// OV2640: 8-bit registers in two banks; bit 8 of the get_reg address selects the sensor bank
bool readExposureOV2640(sensor_t *s, int &exposure, float &gain) {
    const int SENSOR_BANK = 0x100;
    int gainReg = s->get_reg(s, SENSOR_BANK | 0x00, 0xFF);  // GAIN
    int reg04   = s->get_reg(s, SENSOR_BANK | 0x04, 0x03);  // AEC[1:0]
    int aec     = s->get_reg(s, SENSOR_BANK | 0x10, 0xFF);  // AEC[9:2]
    int reg45   = s->get_reg(s, SENSOR_BANK | 0x45, 0x3F);  // AEC[15:10]
    if (gainReg < 0 || reg04 < 0 || aec < 0 || reg45 < 0) {
        exposureError = "OV2640 register read failed";
        return false;
    }
    exposure = (reg45 << 10) | (aec << 2) | reg04;
    // Gain = (bit7+1)(bit6+1)(bit5+1)(bit4+1)(1 + bits[3:0]/16)
    gain = ((gainReg >> 7 & 1) + 1) * ((gainReg >> 6 & 1) + 1) *
           ((gainReg >> 5 & 1) + 1) * ((gainReg >> 4 & 1) + 1) *
           (1.0f + (gainReg & 0x0F) / 16.0f);
    return true;
}

// OV3660 / OV5640: 16-bit register addresses, same AEC/AGC layout
bool readExposureOV3660(sensor_t *s, int &exposure, float &gain) {
    int e0 = s->get_reg(s, 0x3500, 0xFF);  // exposure[19:16]
    int e1 = s->get_reg(s, 0x3501, 0xFF);  // exposure[15:8]
    int e2 = s->get_reg(s, 0x3502, 0xFF);  // exposure[7:0] (low 4 bits are fractional)
    int g0 = s->get_reg(s, 0x350A, 0xFF);  // gain[9:8]
    int g1 = s->get_reg(s, 0x350B, 0xFF);  // gain[7:0]
    if (e0 < 0 || e1 < 0 || e2 < 0 || g0 < 0 || g1 < 0) {
        exposureError = "OV3660/OV5640 register read failed";
        return false;
    }
    exposure = ((e0 & 0x0F) << 12) | (e1 << 4) | (e2 >> 4);  // in lines
    gain = (((g0 & 0x03) << 8) | g1) / 16.0f;                // 16 = 1x
    if (gain < 1.0f) gain = 1.0f;
    return true;
}

// Read the camera's current auto exposure and gain from its registers.
bool readExposureAndGain(int &exposure, float &gain) {
    sensor_t *s = esp_camera_sensor_get();
    if (!s) {
        exposureError = "no sensor";
        return false;
    }
    if (!s->get_reg) {
        exposureError = "driver has no get_reg";
        return false;
    }
    switch (s->id.PID) {
        case OV2640_PID: return readExposureOV2640(s, exposure, gain);
        case OV3660_PID:
        case OV5640_PID: return readExposureOV3660(s, exposure, gain);
        default:
            exposureError = "unsupported sensor";
            return false;
    }
}

// Combine pixel brightness with exposure and gain into a 0-255 light level.
int computeLightLevel(int pixelAverage) {
    int exposure;
    float gain;
    if (!readExposureAndGain(exposure, gain)) {
        lastExposure = -1;
        lastGain = -1;
        return pixelAverage;  // not an OV2640: fall back to plain pixel brightness
    }
    lastExposure = exposure;
    lastGain = gain;
    float ev = -log2f((float)max(exposure, 1) * gain);
    float level = (ev - LIGHT_EV_MIN) * 255.0f / (LIGHT_EV_MAX - LIGHT_EV_MIN);
    return constrain((int)level, 0, 255);
}
unsigned long lastMotionMs = 0;
bool motionSeen = false;
int prevMean = 0;                // average brightness of prevFrame
int motionStreak = 0;            // comparisons in a row over the threshold
float peakChangedPercent = 0;    // highest % while motion is held

bool motionActive() {
    return motionSeen && millis() - lastMotionMs < MOTION_HOLD_MS;
}
unsigned long lastMotionCheck = 0;

// Compare a JPEG frame with the previous one; updates the motion state.
void checkMotion(camera_fb_t *fb) {
    size_t w = fb->width / 8;
    size_t h = fb->height / 8;
    size_t pixels = w * h;
    if (pixels == 0 || pixels > MOTION_MAX_PIXELS) {
        return;
    }
    if (!jpg2rgb565(fb->buf, fb->len, rgb565Buf, JPG_SCALE_8X)) {
        return;
    }

    // Pass 1: RGB565 (high byte first) -> brightness 0-255, and the frame's average.
    // The gray values are written over the start of rgb565Buf, which pass 1 has
    // already read (byte i is written after bytes 2i and 2i+1 are read).
    uint32_t brightnessSum = 0;
    for (size_t i = 0; i < pixels; i++) {
        uint16_t c = (rgb565Buf[2 * i] << 8) | rgb565Buf[2 * i + 1];
        uint8_t r = (c >> 11) << 3;
        uint8_t g = ((c >> 5) & 0x3F) << 2;
        uint8_t b = (c & 0x1F) << 3;
        uint8_t gray = (r * 77 + g * 150 + b * 29) >> 8;
        rgb565Buf[i] = gray;
        brightnessSum += gray;
    }
    int mean = brightnessSum / pixels;

    // Pass 2: 3x3 blur into the second half of rgb565Buf. In the dark the camera runs
    // at high gain and single pixels flicker; averaging neighbours cancels that out,
    // while a real object covering several pixels still shows.
    uint8_t *gray8 = rgb565Buf;
    uint8_t *smooth = rgb565Buf + pixels;
    for (size_t y = 0; y < h; y++) {
        for (size_t x = 0; x < w; x++) {
            int sum = 0, n = 0;
            for (int dy = -1; dy <= 1; dy++) {
                int yy = (int)y + dy;
                if (yy < 0 || yy >= (int)h) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    int xx = (int)x + dx;
                    if (xx < 0 || xx >= (int)w) continue;
                    sum += gray8[yy * w + xx];
                    n++;
                }
            }
            smooth[y * w + x] = sum / n;
        }
    }

    // Pass 3: compare with the previous frame, after taking away each frame's
    // average. A change of the whole picture's brightness (auto exposure hunting,
    // mains flicker, a light switching) then cancels out; only local changes count.
    size_t changed = 0;
    for (size_t i = 0; i < pixels; i++) {
        uint8_t gray = smooth[i];
        if (prevPixels == pixels) {
            int diff = ((int)gray - mean) - ((int)prevFrame[i] - prevMean);
            if (abs(diff) > motionPixelThreshold) {
                changed++;
            }
        }
        prevFrame[i] = gray;
    }

    if (prevPixels == pixels) {
        lastChangedPercent = changed * 100.0f / pixels;
        // Only count it after MOTION_CONFIRM_FRAMES comparisons in a row, so one-off
        // spikes don't trigger.
        if (lastChangedPercent >= motionPercentThreshold) {
            motionStreak++;
        } else {
            motionStreak = 0;
        }
        if (motionStreak >= MOTION_CONFIRM_FRAMES) {
            // Peak % while motion is held, so get:motion shows what triggered it
            if (!motionActive() || lastChangedPercent > peakChangedPercent) {
                peakChangedPercent = lastChangedPercent;
            }
            lastMotionMs = millis();
            motionSeen = true;
        }
    }
    prevPixels = pixels;
    prevMean = mean;
    lastPixelAverage = mean;
    lastBrightness = computeLightLevel(lastPixelAverage);
    updateAverageLight();
}

// Fold lastBrightness into the slow night/day average (see AVERAGE_LIGHT_LEVELS).
void updateAverageLight() {
    unsigned long now = millis();
    bool lightsOn = bbbLightsOn && now - bbbLightsReportMs < LIGHTS_REPORT_MS;
    bool settling = bbbLightsOffMs != 0 && now - bbbLightsOffMs < LIGHT_SETTLE_MS;
    if (lightsOn || settling || motionActive()) {
        lightOutlierSinceMs = 0;
        return;  // this frame doesn't show the natural light level
    }

    if (averageLight < 0) {
        averageLight = lastBrightness;  // first usable frame
    } else {
        float diff = lastBrightness - averageLight;
        if (fabsf(diff) < LIGHT_LEVEL_OUTLIERS) {
            averageLight += diff / AVERAGE_LIGHT_LEVELS;  // float, so it can rise as well as fall
            lightOutlierSinceMs = 0;
        } else {
            // Outlier: skip it, but if the light has really changed (frames stay on the same
            // side for LIGHT_RESYNC_MS) jump to the new level.
            int sign = diff > 0 ? 1 : -1;
            if (lightOutlierSinceMs == 0 || sign != lightOutlierSign) {
                lightOutlierSinceMs = now;
                lightOutlierSign = sign;
            } else if (now - lightOutlierSinceMs >= LIGHT_RESYNC_MS) {
                averageLight = lastBrightness;
                lightOutlierSinceMs = 0;
            }
        }
    }
    averageLightLevel = (int)(averageLight + 0.5f);
}

// set:lights:<0|1> - the BeagleBone says whether any of its lights are on. Resent with every
// request; expires after LIGHTS_REPORT_MS so a stopped BeagleBone can't freeze the average.
void setLights(bool on) {
    unsigned long now = millis();
    bool wasOn = bbbLightsOn && now - bbbLightsReportMs < LIGHTS_REPORT_MS;
    if (wasOn && !on) {
        bbbLightsOffMs = now;
    }
    bbbLightsOn = on;
    bbbLightsReportMs = now;
    Serial.printf("LIGHTS,%d\n", on ? 1 : 0);
}

void updateMotion() {
    if (!cameraReady || millis() - lastMotionCheck < MOTION_CHECK_MS) {
        return;
    }
    lastMotionCheck = millis();

    camera_fb_t *fb = grabFrame();
    if (!fb) {
        return;
    }
    checkMotion(fb);
    esp_camera_fb_return(fb);
}

// Prints: BRIGHTNESS,<light level>,<pixel average>,<exposure>,<gain>,<average light level or -1>
// Updated every MOTION_CHECK_MS by updateMotion(). The raw values help tune LIGHT_EV_MIN/MAX.
void printBrightness() {
    Serial.printf("BRIGHTNESS,%d,%d,%d,%.2f,%d\n", lastBrightness, lastPixelAverage, lastExposure, lastGain, averageLightLevel);
}

// Prints: MOTION,<0|1>,<changed %>,<ms since last motion or -1>,<brightness 0-255 or -1>,
//         <average light level 0-255 or -1>
// While motion is active the % is the peak that triggered it, otherwise the latest.
void printMotion() {
    long since = motionSeen ? (long)(millis() - lastMotionMs) : -1;
    bool active = motionActive();
    Serial.printf("MOTION,%d,%.1f,%ld,%d,%d\n", active ? 1 : 0,
                  active ? peakChangedPercent : lastChangedPercent, since, lastBrightness, averageLightLevel);
}

// get:image:motion - MOTION line, then the JPEG
void getImageWithMotion() {
    camera_fb_t *fb = grabFrame();
    if (!fb) {
        Serial.println("ERROR,CAMERA_CAPTURE_FAILED");
        return;
    }
    checkMotion(fb);  // use this frame for motion too
    lastMotionCheck = millis();

    printMotion();
    Serial.printf("IMAGE_START,%u\n", (unsigned)fb->len);
    Serial.write(fb->buf, fb->len);
    Serial.println("\nIMAGE_END");
    esp_camera_fb_return(fb);
}

void printCameraStatus() {

    Serial.println("\n========== CAMERA STATUS ==========");

    Serial.print("Camera       : ");
    Serial.println(cameraReady ? "Ready" : "Not initialised");

    if (cameraReady) {
        sensor_t *sensor = esp_camera_sensor_get();

        if (sensor != nullptr) {
            camera_sensor_info_t *info = esp_camera_sensor_get_info(&sensor->id);
            Serial.printf("Sensor       : %s (PID 0x%04X)\n", info ? info->name : "unknown", sensor->id.PID);

            // Exposure diagnostics - raw register reads and the decoded values
            if (sensor->get_reg) {
                if (sensor->id.PID == OV2640_PID) {
                    Serial.printf("Regs (OV2640): GAIN=%d REG04=%d AEC=%d REG45=%d\n",
                                  sensor->get_reg(sensor, 0x100, 0xFF), sensor->get_reg(sensor, 0x104, 0xFF),
                                  sensor->get_reg(sensor, 0x110, 0xFF), sensor->get_reg(sensor, 0x145, 0xFF));
                } else {
                    Serial.printf("Regs (16-bit): 3500=%d 3501=%d 3502=%d 350A=%d 350B=%d\n",
                                  sensor->get_reg(sensor, 0x3500, 0xFF), sensor->get_reg(sensor, 0x3501, 0xFF),
                                  sensor->get_reg(sensor, 0x3502, 0xFF), sensor->get_reg(sensor, 0x350A, 0xFF),
                                  sensor->get_reg(sensor, 0x350B, 0xFF));
                }
            }
            int exposure;
            float gain;
            if (readExposureAndGain(exposure, gain)) {
                Serial.printf("Exposure     : %d lines, gain %.2fx\n", exposure, gain);
            } else {
                Serial.printf("Exposure     : unavailable (%s)\n", exposureError);
            }

            Serial.print("Resolution   : ");
            switch (sensor->status.framesize) {
                case FRAMESIZE_QQVGA:  Serial.println("160x120"); break;
                case FRAMESIZE_QVGA:   Serial.println("320x240"); break;
                case FRAMESIZE_VGA:    Serial.println("640x480"); break;
                case FRAMESIZE_SVGA:   Serial.println("800x600"); break;
                case FRAMESIZE_XGA:    Serial.println("1024x768"); break;
                case FRAMESIZE_HD:     Serial.println("1280x720"); break;
                case FRAMESIZE_SXGA:   Serial.println("1280x1024"); break;
                case FRAMESIZE_UXGA:   Serial.println("1600x1200"); break;
                default: Serial.println("Other"); break;
            }

            Serial.print("Brightness   : ");
            Serial.println(sensor->status.brightness);

            Serial.print("Contrast     : ");
            Serial.println(sensor->status.contrast);
        }
    }

    Serial.println("===================================");
}

// set:motion:<percent>[,<pixel>] - e.g. "set:motion:10" or "set:motion:10,30"
void setMotionSettings(String args) {
    int comma = args.indexOf(',');
    float percent = (comma < 0 ? args : args.substring(0, comma)).toFloat();
    if (percent >= 0.1f && percent <= 100.0f) {
        motionPercentThreshold = percent;
    }
    if (comma >= 0) {
        int pixel = args.substring(comma + 1).toInt();
        if (pixel >= 1 && pixel <= 255) {
            motionPixelThreshold = pixel;
        }
    }
    Serial.printf("MOTION_SETTINGS,%.1f,%d\n", motionPercentThreshold, motionPixelThreshold);
}

void handleSerial() {

    if (Serial.available()) {

        String command = Serial.readStringUntil('\n');
        command.trim();

        if (command == "get:camera") {
            printCameraStatus();
        } else if (command == "get:image") {
            getImage();
        } else if (command == "get:brightness") {
            printBrightness();
        } else if (command == "get:motion") {
            printMotion();
        } else if (command == "get:image:motion") {
            getImageWithMotion();
        } else if (command.startsWith("set:motion:")) {
            setMotionSettings(command.substring(11));
        } else if (command.startsWith("set:lights:")) {
            setLights(command.substring(11).toInt() != 0);
        } else if (command == "reset") {
            Serial.println("RESETTING");
            Serial.flush();
            ESP.restart();  // comes back with BOOT,SOFTWARE
        } else if (command == "test:watchdog") {
            // Deliberately hang without feeding the watchdog. After WDT_TIMEOUT_S
            // the board should reboot and print BOOT,TASK_WATCHDOG.
            Serial.printf("HANGING,expect reboot in %d s\n", WDT_TIMEOUT_S);
            Serial.flush();
            while (true) {
                delay(100);
            }
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    // Tells the host why the board (re)started, e.g. BOOT,TASK_WATCHDOG
    Serial.printf("BOOT,%s\n", resetReasonName(esp_reset_reason()));

    camera_config_t config;

    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;

    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;

    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;

    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;

    config.frame_size = FRAMESIZE_QVGA;  // 320x240: faster motion detection and serial transfer
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_PSRAM;

    if (esp_camera_init(&config) != ESP_OK) {
        Serial.println("Camera initialisation failed!");
    } else {
        cameraReady = true;
    }

    startWatchdog();
}

void loop() {
    esp_task_wdt_reset();  // "still alive" - if this stops for WDT_TIMEOUT_S, the board reboots
    handleSerial();
    updateMotion();
    delay(20);
}
