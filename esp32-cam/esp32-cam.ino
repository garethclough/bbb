/*
*  Board: esp32 2.0.17
*  Use Board: AI Thinker ESP32-CAM
*
*  Serial: 115200
*
*  Serial commands:
*    get:camera        camera status
*    get:image         JPEG:  IMAGE_START,<len>\n <jpeg> \nIMAGE_END
*    get:motion        MOTION,<0|1>,<changed %>,<ms since last motion or -1>
*    get:image:motion  MOTION line, then a JPEG (same format as get:image)
*    reset             reboot now (prints RESETTING, then BOOT,SOFTWARE after restart)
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
#define MOTION_PIXEL_THRESHOLD 25    // brightness change (0-255) for a pixel to count as changed
#define MOTION_PERCENT         5.0   // % of pixels that must change to count as motion
#define MOTION_HOLD_MS         2000  // report motion for this long after the last change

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
unsigned long lastMotionMs = 0;
bool motionSeen = false;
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

    size_t changed = 0;
    for (size_t i = 0; i < pixels; i++) {
        // RGB565, high byte first -> approximate brightness 0-255
        uint16_t c = (rgb565Buf[2 * i] << 8) | rgb565Buf[2 * i + 1];
        uint8_t r = (c >> 11) << 3;
        uint8_t g = ((c >> 5) & 0x3F) << 2;
        uint8_t b = (c & 0x1F) << 3;
        uint8_t gray = (r * 77 + g * 150 + b * 29) >> 8;

        if (prevPixels == pixels && abs((int)gray - (int)prevFrame[i]) > MOTION_PIXEL_THRESHOLD) {
            changed++;
        }
        prevFrame[i] = gray;
    }

    if (prevPixels == pixels) {
        lastChangedPercent = changed * 100.0f / pixels;
        if (lastChangedPercent >= MOTION_PERCENT) {
            lastMotionMs = millis();
            motionSeen = true;
        }
    }
    prevPixels = pixels;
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

bool motionActive() {
    return motionSeen && millis() - lastMotionMs < MOTION_HOLD_MS;
}

// Prints: MOTION,<0|1>,<changed %>,<ms since last motion or -1>
void printMotion() {
    long since = motionSeen ? (long)(millis() - lastMotionMs) : -1;
    Serial.printf("MOTION,%d,%.1f,%ld\n", motionActive() ? 1 : 0, lastChangedPercent, since);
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

void handleSerial() {

    if (Serial.available()) {

        String command = Serial.readStringUntil('\n');
        command.trim();

        if (command == "get:camera") {
            printCameraStatus();
        } else if (command == "get:image") {
            getImage();
        } else if (command == "get:motion") {
            printMotion();
        } else if (command == "get:image:motion") {
            getImageWithMotion();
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
