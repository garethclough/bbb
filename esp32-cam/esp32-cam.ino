/*
*  Use Board: AI Thinker ESP32-CAM
*
*  Serial: 115200
*/


#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include "jpeg_decoder.h"  // Espressif esp_jpeg component (ESP32 Arduino core 3.x)
#include "secrets.h"  // copy secrets.example.h to secrets.h and set your Wi-Fi credentials

String ssid = WIFI_SSID;
String password = WIFI_PASSWORD;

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

// ---------------------------------------------------------------------------
// Link to the BeagleBone
//
// CAM_LINK_USB 1: the ESP32-CAM stays on its USB programmer board (ESP32-CAM-MB) and that board's
//                 USB cable plugs into the BeagleBone's USB-A port (appears as /dev/ttyUSB0).
//                 Uses the ESP32's main serial port, so the Arduino Serial Monitor must be set to
//                 CAM_SERIAL_BAUD, and debug text shares the link (the BeagleBone skips over it).
// CAM_LINK_USB 0: jumper wires on UART2. GPIO 13/14 are free when the SD card is unused.
//                 Don't use GPIO 12: it is a boot strapping pin and the BBB's idle-high TX
//                 would stop the ESP32 booting.
//
// USE_WIFI 0 skips Wi-Fi and the web server: the serial link doesn't need them, and Wi-Fi is
// the ESP32's biggest power draw (important when the BeagleBone powers it).
// ---------------------------------------------------------------------------
#define CAM_LINK_USB      1
#define USE_WIFI          0
#define CAM_SERIAL_RX_PIN 13      // CAM_LINK_USB 0 only: connect to BBB TX (P9_24)
#define CAM_SERIAL_TX_PIN 14      // CAM_LINK_USB 0 only: connect to BBB RX (P9_26)
#define CAM_SERIAL_BAUD   921600  // must match CAMERA_SERIAL_BAUD in control-house.py

#if CAM_LINK_USB
HardwareSerial &CamSerial = Serial;
#else
HardwareSerial CamSerialPort(2);
HardwareSerial &CamSerial = CamSerialPort;
#endif
String camSerialCommand;

void runConsoleCommand(String command);

WebServer server(80);
bool cameraReady = false;

// ---------------------------------------------------------------------------
// Motion detection
//
// Every MOTION_INTERVAL_MS a frame is decoded at 1/8 scale (80x60 for VGA) to greyscale and
// compared with a slowly-updated background. Each pixel has the frame's average brightness
// subtracted first, so the whole room getting brighter/darker (e.g. the lights we control
// switching on) is not mistaken for movement.
// ---------------------------------------------------------------------------
#define MOTION_INTERVAL_MS     250
#define MOTION_PIXEL_DIFF      25          // grey-level change (0-255) for a pixel to count as changed
#define MOTION_MIN_PERMILLE    20          // more than 2% of pixels changed = motion
#define LIGHTING_MIN_PERMILLE  500         // more than 50% changed = lighting change, not motion
#define MOTION_HOLD_MS         1000        // keep reporting motion this long after it was last seen
#define MOTION_REPORT_MS       2000        // resend the motion state at least this often (heartbeat)
#define MOTION_MAX_PIXELS      (100 * 75)  // enough for up to SVGA at 1/8 scale

uint8_t motionRgb[MOTION_MAX_PIXELS * 3];  // decoder output (RGB888)
uint8_t motionCurrent[MOTION_MAX_PIXELS];
uint8_t motionBackground[MOTION_MAX_PIXELS];
bool motionHaveBackground = false;
uint16_t motionWidth = 0, motionHeight = 0;
int motionBackgroundMean = 0;
uint16_t motionPermille = 0;           // share of pixels that changed in the latest check (0-1000)
bool motionEverSeen = false;
unsigned long lastMotionMs = 0;
unsigned long lastMotionCheckMs = 0;
unsigned long lastMotionReportMs = 0;
bool lastReportedMotion = false;

// Decode a JPEG at 1/8 scale into motionCurrent as greyscale. Returns false on failure.
bool decodeGrey(const uint8_t *jpeg, size_t len, uint16_t &width, uint16_t &height) {
    esp_jpeg_image_cfg_t cfg = {};
    cfg.indata = (uint8_t *)jpeg;
    cfg.indata_size = len;
    cfg.outbuf = motionRgb;
    cfg.outbuf_size = sizeof(motionRgb);
    cfg.out_format = JPEG_IMAGE_FORMAT_RGB888;
    cfg.out_scale = JPEG_IMAGE_SCALE_1_8;

    esp_jpeg_image_output_t info = {};
    if (esp_jpeg_get_image_info(&cfg, &info) != ESP_OK ||
        (uint32_t)info.width * info.height > MOTION_MAX_PIXELS) {
        return false;
    }
    cfg.priv.read = 0;  // reset the decoder's read position after the info call
    if (esp_jpeg_decode(&cfg, &info) != ESP_OK) {
        return false;
    }

    width = info.width;
    height = info.height;
    uint32_t pixels = (uint32_t)width * height;
    const uint8_t *p = motionRgb;
    for (uint32_t i = 0; i < pixels; i++, p += 3) {
        motionCurrent[i] = (p[0] + 2 * p[1] + p[2]) >> 2;  // RGB -> grey
    }
    return true;
}

bool motionActive() {
    return motionEverSeen && millis() - lastMotionMs < MOTION_HOLD_MS;
}

void checkMotion() {
    if (!cameraReady || millis() - lastMotionCheckMs < MOTION_INTERVAL_MS) {
        return;
    }
    lastMotionCheckMs = millis();

    camera_fb_t * fb = esp_camera_fb_get();
    if (!fb) {
        return;
    }
    uint16_t width = 0, height = 0;
    bool decoded = decodeGrey(fb->buf, fb->len, width, height);
    esp_camera_fb_return(fb);
    if (!decoded) {
        return;
    }

    uint32_t pixels = (uint32_t)width * height;
    uint32_t sum = 0;
    for (uint32_t i = 0; i < pixels; i++) {
        sum += motionCurrent[i];
    }
    int mean = sum / pixels;

    if (!motionHaveBackground || width != motionWidth || height != motionHeight) {
        memcpy(motionBackground, motionCurrent, pixels);
        motionBackgroundMean = mean;
        motionWidth = width;
        motionHeight = height;
        motionHaveBackground = true;
        return;
    }

    uint32_t changed = 0;
    for (uint32_t i = 0; i < pixels; i++) {
        int diff = ((int)motionCurrent[i] - mean) - ((int)motionBackground[i] - motionBackgroundMean);
        if (abs(diff) > MOTION_PIXEL_DIFF) {
            changed++;
        }
    }
    motionPermille = changed * 1000 / pixels;

    if (motionPermille >= LIGHTING_MIN_PERMILLE) {
        // Most of the picture changed at once: a light switched or the camera re-exposed. Start afresh.
        memcpy(motionBackground, motionCurrent, pixels);
        motionBackgroundMean = mean;
        return;
    }

    if (motionPermille >= MOTION_MIN_PERMILLE) {
        lastMotionMs = millis();
        motionEverSeen = true;
    }

    // Blend this frame into the background so slow changes (daylight, shadows) are absorbed
    uint32_t backgroundSum = 0;
    for (uint32_t i = 0; i < pixels; i++) {
        motionBackground[i] = (motionBackground[i] * 3 + motionCurrent[i]) / 4;
        backgroundSum += motionBackground[i];
    }
    motionBackgroundMean = backgroundSum / pixels;
}

// ---------------------------------------------------------------------------
// Serial link to the BeagleBone
//
// Every message is: 3-byte tag + uint32 length + payload + uint32 byte-sum of payload.
// Integers are little-endian (the ESP32's native order).
//   BBB -> ESP32:  "CAPTURE\n"          ESP32 replies "JPG" (JPEG payload) or "ERR" (empty)
//   ESP32 -> BBB:  "MOT", sent by itself whenever motion starts/stops and every MOTION_REPORT_MS.
//                  Payload: uint8 motion (0/1), uint8 reserved, uint16 changed per-mille.
// ---------------------------------------------------------------------------
void sendSerialMessage(const char *tag, const uint8_t *payload, uint32_t length) {
    uint32_t checksum = 0;
    for (uint32_t i = 0; i < length; i++) {
        checksum += payload[i];
    }
    CamSerial.write((const uint8_t *)tag, 3);
    CamSerial.write((const uint8_t *)&length, sizeof(length));
    if (length > 0) {
        CamSerial.write(payload, length);
    }
    CamSerial.write((const uint8_t *)&checksum, sizeof(checksum));
}

void sendFrameOverSerial() {
    camera_fb_t * fb = cameraReady ? esp_camera_fb_get() : nullptr;
    if (!fb) {
        sendSerialMessage("ERR", nullptr, 0);
        return;
    }
    sendSerialMessage("JPG", fb->buf, fb->len);
    esp_camera_fb_return(fb);
}

void reportMotionOverSerial() {
    bool motion = motionActive();
    if (motion == lastReportedMotion && millis() - lastMotionReportMs < MOTION_REPORT_MS) {
        return;
    }
    uint8_t payload[4] = {
        (uint8_t)(motion ? 1 : 0),
        0,
        (uint8_t)(motionPermille & 0xFF),
        (uint8_t)(motionPermille >> 8),
    };
    sendSerialMessage("MOT", payload, sizeof(payload));
    lastReportedMotion = motion;
    lastMotionReportMs = millis();
}

void handleCamSerial() {
    while (CamSerial.available()) {
        char c = CamSerial.read();
        if (c == '\n') {
            camSerialCommand.trim();
            if (camSerialCommand == "CAPTURE") {
                sendFrameOverSerial();
            }
#if CAM_LINK_USB
            else {
                runConsoleCommand(camSerialCommand);  // get:status etc. typed in the Serial Monitor
            }
#endif
            camSerialCommand = "";
        } else if (camSerialCommand.length() < 96) {
            camSerialCommand += c;
        }
    }
}

void handleMotion() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json",
        String("{\"motion\":") + (motionActive() ? "true" : "false") +
        ",\"level\":" + motionPermille + "}");
}

void handleCapture() {
    camera_fb_t * fb = esp_camera_fb_get();

    if (!fb) {
        server.send(500, "text/plain", "Camera capture failed");
        return;
    }

    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Content-Disposition", "inline; filename=capture.jpg");

    server.setContentLength(fb->len);
    server.send(200, "image/jpeg", "");

    WiFiClient client = server.client();
    client.write(fb->buf, fb->len);

    esp_camera_fb_return(fb);
}

void handleRoot() {
    server.send(200, "text/html",
        "<html><body>"
        "<h2>ESP32-CAM</h2>"
        "<img src='/capture' width='640'>"
        "<p><a href='/capture'>Capture image</a></p>"
        "</body></html>");
}

void printWifiStatus() {

    Serial.println("\n========== WIFI STATUS ==========");

    if (WiFi.status() == WL_CONNECTED) {

        Serial.println("Status       : Connected");
        Serial.print("SSID         : ");
        Serial.println(WiFi.SSID());

        Serial.print("IP Address   : ");
        Serial.println(WiFi.localIP());

        Serial.print("Gateway      : ");
        Serial.println(WiFi.gatewayIP());

        Serial.print("Subnet Mask  : ");
        Serial.println(WiFi.subnetMask());

        Serial.print("DNS 1        : ");
        Serial.println(WiFi.dnsIP(0));

        Serial.print("DNS 2        : ");
        Serial.println(WiFi.dnsIP(1));

        Serial.print("MAC Address  : ");
        Serial.println(WiFi.macAddress());

        Serial.print("WiFi Channel : ");
        Serial.println(WiFi.channel());

        Serial.print("Signal (RSSI): ");
        Serial.print(WiFi.RSSI());
        Serial.println(" dBm");

    } else {

        Serial.println("Status       : Disconnected");
        Serial.print("WiFi Status  : ");
        Serial.println(WiFi.status());
    }

    Serial.println("=================================");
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

void changeWiFi(String command) {

    command.remove(0, 5);  // Remove "wifi:"

    int separator = command.indexOf(',');

    if (separator < 0) {
        Serial.println("Usage: wifi:SSID,PASSWORD");
        return;
    }

    String newSSID = command.substring(0, separator);
    String newPassword = command.substring(separator + 1);

    newSSID.trim();

    if (newSSID.length() == 0) {
        Serial.println("Invalid SSID");
        return;
    }

    Serial.println("Changing WiFi network...");

    WiFi.disconnect(true);
    delay(500);

    ssid = newSSID;
    password = newPassword;

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), password.c_str());

    Serial.print("Connecting to ");
    Serial.println(ssid);

    unsigned long start = millis();

    while (WiFi.status() != WL_CONNECTED &&
           millis() - start < 20000) {
        delay(500);
        Serial.print(".");
    }

    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("WiFi connected!");
        Serial.print("IP address: ");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("WiFi connection failed!");
    }
}

void runConsoleCommand(String command) {
    if (command == "get:status") {
        printWifiStatus();
    } else if (command == "get:camera") {
        printCameraStatus();
    } else if (command.startsWith("wifi:")) {
        changeWiFi(command);
    }
}

void handleSerial() {
#if !CAM_LINK_USB  // with the USB link, handleCamSerial() reads the console commands instead
    if (Serial.available()) {
        String command = Serial.readStringUntil('\n');
        command.trim();
        runConsoleCommand(command);
    }
#endif
}

void connectWiFi() {
    bool wifiConnected = false;

    Serial.println("\nWiFi test starting");

    WiFi.mode(WIFI_STA);

    Serial.println("Scanning networks...");

    int n = WiFi.scanNetworks();

    Serial.printf("Found %d networks\n", n);

    for (int i = 0; i < n; i++) {
        Serial.printf("%s : %d dBm\n",
                      WiFi.SSID(i).c_str(),
                      WiFi.RSSI(i));
    }

    Serial.println("\nConnecting...");

    WiFi.begin(ssid.c_str(), password.c_str());

    for (int i = 0; i < 20; i++) {
        delay(1000);
        Serial.printf("WiFi status: %d\n", (int)WiFi.status());

        if (WiFi.status() == WL_CONNECTED) {
            Serial.println("CONNECTED!");
            Serial.println(WiFi.localIP());
            wifiConnected = true;
            break;
        }
    }

    if (!wifiConnected) {
        Serial.println("Connection timed out");
    }
}

void setup() {
#if CAM_LINK_USB
    Serial.begin(CAM_SERIAL_BAUD);
#else
    Serial.begin(115200);
    CamSerial.begin(CAM_SERIAL_BAUD, SERIAL_8N1, CAM_SERIAL_RX_PIN, CAM_SERIAL_TX_PIN);
#endif
    delay(2000);

#if USE_WIFI
    connectWiFi();
#else
    WiFi.mode(WIFI_OFF);
    Serial.println("\nWi-Fi disabled (USE_WIFI 0)");
#endif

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

    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = CAMERA_FB_IN_PSRAM;

    if (esp_camera_init(&config) != ESP_OK) {
        Serial.println("Camera initialisation failed!");
    } else {
        cameraReady = true;
    }

#if USE_WIFI
    server.on("/", handleRoot);
    server.on("/capture", handleCapture);
    server.on("/motion", handleMotion);

    server.begin();

    Serial.println("Web server started");
#endif
}

void loop() {
#if USE_WIFI
    server.handleClient();
#endif
    handleSerial();
    handleCamSerial();
    checkMotion();
    reportMotionOverSerial();
    delay(20);
}
