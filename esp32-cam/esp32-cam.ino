/*
*  Use Board: AI Thinker ESP32-CAM
*
*  Serial: 115200
*/


#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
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

WebServer server(80);
bool cameraReady = false;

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

void handleSerial() {

    if (Serial.available()) {

        String command = Serial.readStringUntil('\n');
        command.trim();

        if (command == "get:status") {
            printWifiStatus();
        } else if (command == "get:camera") {
            printCameraStatus();
        } else if (command.startsWith("wifi:")) {
            changeWiFi(command);
        }
    }
}

void setup() {
    bool wifiConnected = false;

    Serial.begin(115200);
    delay(2000);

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

    server.on("/", handleRoot);
    server.on("/capture", handleCapture);

    server.begin();

    Serial.println("Web server started");
}

void loop() {
    server.handleClient();
    handleSerial();
    delay(20);
}
