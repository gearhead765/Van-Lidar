/*******************************************************************************************
 Van Lidar

    ESP32 application to read distance sensor data from one or two Benewake TF02 Pro Lidar
    rangefinder(s) and transmit those readings using the ESP-NOW protocol to an
    ESP32 receiver app.

    The /setup page allows configuration of the Access Point, WiFi network,
    sensor calibration, and firmware updates.  The AP name is VanLidar_nnnn,
    where nnnn is the last four hex digits of the device's factory MAC address.
    Change the AP credentials using /setup, or recover the defaults by holding the ESP32
    BOOT button for 5 seconds during startup.

    Connect this device and VanLevel to the same 2.4 GHz access point so ESP-NOW follows
    the router's channel automatically. The Receiver MAC address must match the STA MAC
    reported in the VanLevel app setup page. Setup remains available through the SoftAP.

  Over The Air updates are handled by ElegantOTA
  https://github.com/ayushsharma82/ElegantOTA.

    Firmware OTA updates:
      Firmware .bin files are created by selecting "Sketch>Export Compiled Binary"
      The generated file will be saved under your project folder inside a Build
      folder then a series of other folders. The file with the .ino.bin extension
      is the one you should upload to your board using the ElegantOTA web page.

    LittleFS OTA updates:
      You will need the programmer connected, but not the board.
        Press [Ctrl] + [Shift] + [P] to open the command palette.
        Select "Upload Little FS to Pico/ESP8266/ESP32".
      You'll get an error because there isn't any ESP32 board connected – don't worry,
      it will still create a .bin file from the data folder.  In the debugging window
      you'll see the .littlefs.bin file location.  Probably in
      "C:\Users\<username>\AppData\Local\Temp\".

*******************************************************************************************/
const char* VERSION = "1.0.0c";

#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <Arduino_JSON.h>
#include <Preferences.h>
#include <ElegantOTA.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>

#define DEBUG_SERIAL 0
#if DEBUG_SERIAL
  #define DBG_PRINT(...) Serial.print(__VA_ARGS__)
  #define DBG_PRINTLN(...) Serial.println(__VA_ARGS__)
  #define DBG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define DBG_PRINT(...) do {} while (0)
  #define DBG_PRINTLN(...) do {} while (0)
  #define DBG_PRINTF(...) do {} while (0)
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include <driver/temperature_sensor.h>
#endif

// Comment out to show plain text passwords in serial monitor
#define HIDE_PASSWORDS

// SoftAP and STA configuration
constexpr char APP_NAME[] = "VanLidar";
constexpr char DEFAULT_ADMIN_NAME[] = "VanLidar";
constexpr char DEFAULT_ADMIN_PASSWORD[] = "12345678";
constexpr char DEFAULT_AP_IP[] = "192.168.4.1";
String apSsid;              // Auto-generated: APP_NAME + "_" + last 4 MAC hex digits (never changes)
String adminName;           // Admin name for web authentication
String adminPass;           // Admin password for web auth (doubles as AP password)
String password;
String myIP;
String localIP = "Not Connected";
String wsid;                // Saved WiFi STA SSID
String wpass;               // Saved WiFi STA password
String wifiStatusText = "Starting up";
const unsigned long staRetryInterval = 10000;
unsigned long lastStaRetryAttempt = 0;
volatile bool wifiApplyPending = false;
bool apConnected = false;

// EEPROM storage for configuration values
Preferences preferences;

// Calibration variables - reasonable defaults here, configurable on setup page
float distanceOffset = 0.0f;  // offset in the selected units to account for sensor mounting position

// Timer variables
unsigned long bootStart = 0;  // if non-zero, will restart when bootStart + bootDelay = now
const unsigned long bootDelay = 5000;
unsigned long lastPushTime = 0;      // sensor data ESP-Now push
const unsigned long ESPDelay = 100;  // 100ms across 2 sensors = 50ms interval = 10Hz per sensor

// Webserver pieces
AsyncWebServer server(80);
AsyncEventSource events("/events");

// Three available sensor zones in Van Level app.
// sensor 2 is front cone, sensor 3 is rear cone
const uint8_t SENSOR_COUNT = 2;
const uint8_t SENSOR_IDS[SENSOR_COUNT] = {2, 3};

// Benewake TF02 Pro Lidar Sensor
const uint8_t HEADER_BYTE = 0x59;
const uint16_t LIDAR_CLEAR_CM = 4500;  // TF02 reports 4500 when no reflected signal is detected
#define SENSOR_TIMEOUT_MS 10000UL
#define RX1_PIN D5  // Xiao ESP32S3 pin / Green Wire TF02Pro
#define TX1_PIN D6  // Xiao ESP32S3 pin / White Wire TF02Pro
#define RX2_PIN D8  // Xiao ESP32S3 pin / Green Wire TF02Pro
#define TX2_PIN D7  // Xiao ESP32S3 pin / White Wire TF02Pro

// ESP-NOW configuration
enum DistanceUnits : uint8_t {
  UNITS_CM = 0,
  UNITS_INCH = 1,
  UNITS_M = 2,
  UNITS_FT = 3
};

typedef struct {
  uint8_t id;
  uint8_t units;    // DistanceUnits
  int16_t distance; // tenths of the selected unit (e.g. 1234 = 123.4)
  float obstacleThresholdMm; // Only used by ultrasonic sensor 1; zero for Lidar
} EspNowMessage;

static_assert(sizeof(EspNowMessage) == 8, "Unexpected ESP-NOW packet layout");

const char* DISTANCE_UNIT_NAMES[] = {"cm", "in", "m", "ft"};
const float MILLIMETERS_PER_UNIT[] = {10.0f, 25.4f, 1000.0f, 304.8f};
uint8_t distanceUnits = UNITS_M;

uint8_t receiverMacAddress[6] = {0, 0, 0, 0, 0, 0};
String receiverMacStr = "";

volatile bool lastSendSuccess = false;
unsigned long lastSendTime = 0;

struct SuccessfulReading {
  float distance = 0.0f;
  uint8_t units = UNITS_M;
  int64_t receivedAt = 0;
  bool received = false;
};

portMUX_TYPE readingsMutex = portMUX_INITIALIZER_UNLOCKED;

struct EspNowSendState {
  bool attempted = false;
  bool success = false;
  bool succeeded = false;
  int64_t succeededAt = 0;
};

EspNowSendState sendStates[SENSOR_COUNT];
int8_t pendingSendSensor = -1;
unsigned long sendPendingSince = 0;
volatile uint8_t espNowFails = 0;
volatile bool hasEverSucceeded = false;

// Latest sensor reading for each Lidar sensor
struct LidarSensorState {
  uint8_t frame[9] = {};
  size_t frameLength = 0;
  float latestDistance = -1.0f;
  unsigned long lastReceivedAt = 0;
  SuccessfulReading lastSuccessfulReading;
};

LidarSensorState lidarSensors[SENSOR_COUNT];
uint8_t nextSensor = 0;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
temperature_sensor_handle_t chipTemperatureSensor = nullptr;

void initChipTemperature() {
  temperature_sensor_config_t config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
  esp_err_t result = temperature_sensor_install(&config, &chipTemperatureSensor);
  if (result == ESP_OK) {
    result = temperature_sensor_enable(chipTemperatureSensor);
    if (result != ESP_OK) {
      temperature_sensor_uninstall(chipTemperatureSensor);
      chipTemperatureSensor = nullptr;
    }
  }
  if (result != ESP_OK) Serial.printf("Chip temperature sensor initialization failed: %s\n", esp_err_to_name(result));
}

float readChipTemperature() {
  float celsius = NAN;
  if (chipTemperatureSensor && temperature_sensor_get_celsius(chipTemperatureSensor, &celsius) != ESP_OK) return NAN;
  return celsius;
}
#else
void initChipTemperature() {}
float readChipTemperature() { return temperatureRead(); }
#endif

// Read the latest distance data from the serial interface
// Process everyting in the serial buffer returning only the most recent reading
//   Each measurement frame consists of 9 bytes:
//     • Byte 0 (0x59): Header/Start byte.
//     • Byte 1 (0x59): Header/Start byte.
//     • Byte 2 (High Byte): Upper 8 bits of the distance value.
//     • Byte 3 (Low Byte): Lower 8 bits of the distance value.
//     • Byte 4 (High Byte): Upper 8 bits of the signal strength.
//     • Byte 5 (Low Byte): Lower 8 bits of the signal strength.
//     • Byte 6 (Temperature High Byte)
//     • Byte 7 (Temperature Low Byte)
//     • Byte 8 (Checksum): (Byte 0 + Byte 1 + ... + Byte 7) & 0x00FF.
bool updateSensorData(HardwareSerial &serial, LidarSensorState &sensor) {
  bool received = false;
  float newestDist = 0.0f;

  while (serial.available() > 0) {
    // grab the first full frame
    uint8_t nextByte = (uint8_t)serial.read();
    if (sensor.frameLength == 0 && nextByte != HEADER_BYTE) continue;
    sensor.frame[sensor.frameLength++] = nextByte;
    if (sensor.frameLength < sizeof(sensor.frame)) continue;

    uint8_t checksum = 0;
    for (size_t index = 0; index < sizeof(sensor.frame) - 1; ++index) {
      checksum = (uint8_t)(checksum + sensor.frame[index]);
    }

    if (sensor.frame[0] == HEADER_BYTE && sensor.frame[1] == HEADER_BYTE && checksum == sensor.frame[8]) {
      uint16_t distance = sensor.frame[2] | (sensor.frame[3] << 8);
      uint16_t strength = sensor.frame[4] | (sensor.frame[5] << 8);
      sensor.latestDistance = distance == LIDAR_CLEAR_CM ? distance * 10.0f
        : (strength < 60 || strength == 65535 || distance > LIDAR_CLEAR_CM)
          ? -1.0f : distance * 10.0f;
      sensor.lastReceivedAt = millis();

      if (sensor.latestDistance >= 0) {
        float offset = distance == LIDAR_CLEAR_CM ? 0.0f : distanceOffset;
        newestDist = roundf((sensor.latestDistance
            / MILLIMETERS_PER_UNIT[distanceUnits] + offset) * 10.0f) / 10.0f;
        received = true;
      }
      sensor.frameLength = 0;
    } else {
      memmove(sensor.frame, sensor.frame + 1, sizeof(sensor.frame) - 1);
      sensor.frameLength = sizeof(sensor.frame) - 1;
    }
  }

  // Only enter critical section ONCE per call, with all float math already done
  if (received) {
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&readingsMutex);
    sensor.lastSuccessfulReading.distance = newestDist;
    sensor.lastSuccessfulReading.units = distanceUnits;
    sensor.lastSuccessfulReading.receivedAt = now;
    sensor.lastSuccessfulReading.received = true;
    portEXIT_CRITICAL(&readingsMutex);
  }
  return received;
}

bool waitForSensorResponse(HardwareSerial &serial, const uint8_t *response, size_t length) {
  uint8_t window[6] = {};
  size_t received = 0;
  unsigned long start = millis();
  while (millis() - start < 500) {
    while (serial.available() > 0) {
      uint8_t nextByte = (uint8_t)serial.read();
      if (received < length) {
        window[received++] = nextByte;
      } else {
        memmove(window, window + 1, length - 1);
        window[length - 1] = nextByte;
      }
      if (received == length && memcmp(window, response, length) == 0) return true;
    }
    delay(1);
  }
  return false;
}

bool ensureTF02At20Hz(HardwareSerial &serial, const char *sensorName) {
  // Set frame rate to 20Hz (0x0014): Checksum = (0x5A + 0x06 + 0x03 + 0x14 + 0x00) & 0xFF = 0x77
  const uint8_t rateCommand[] = {0x5A, 0x06, 0x03, 0x14, 0x00, 0x77};
  const uint8_t saveCommand[] = {0x5A, 0x04, 0x11, 0x6F};
  const uint8_t saveResponse[] = {0x5A, 0x05, 0x11, 0x00, 0x70};

  while (serial.available() > 0) serial.read();
  LidarSensorState sample;
  unsigned long start = millis();
  unsigned long previousFrame = 0;
  bool havePreviousFrame = false;
  uint8_t matchingIntervals = 0;
  while (millis() - start < 450) {
    if (updateSensorData(serial, sample)) {
      unsigned long frameTime = sample.lastReceivedAt;
      unsigned long interval = frameTime - previousFrame;
      if (havePreviousFrame && interval >= 40 && interval <= 60) {
        if (++matchingIntervals >= 4) {
          Serial.printf("[%s] Already outputting at approximately 20 Hz; no flash write.\n", sensorName);
          return true;
        }
      } else {
        matchingIntervals = 0;
      }
      previousFrame = frameTime;
      havePreviousFrame = true;
    }
    delay(1);
  }

  Serial.printf("[%s] Setting output rate to 20 Hz.\n", sensorName);
  while (serial.available() > 0) serial.read();
  if (serial.write(rateCommand, sizeof(rateCommand)) != sizeof(rateCommand)) {
    Serial.printf("[%s] Warning: Could not send the 20 Hz command.\n", sensorName);
    return false;
  }
  serial.flush();
  if (!waitForSensorResponse(serial, rateCommand, sizeof(rateCommand))) {
    Serial.printf("[%s] Warning: No 20 Hz command confirmation; settings were not saved.\n", sensorName);
    return false;
  }

  if (serial.write(saveCommand, sizeof(saveCommand)) != sizeof(saveCommand)) {
    Serial.printf("[%s] Warning: Could not send the save command.\n", sensorName);
    return false;
  }
  serial.flush();
  if (!waitForSensorResponse(serial, saveResponse, sizeof(saveResponse))) {
    Serial.printf("[%s] Warning: Sensor did not confirm saving its settings.\n", sensorName);
    return false;
  }
  Serial.printf("[%s] Set to 20 Hz and saved sensor settings.\n", sensorName);
  return true;
}

// Construct an ESP-NOW message containing the latest distance reading for the given sensor
EspNowMessage getDistanceMessage(uint8_t sensorId, const LidarSensorState &sensor) {
  EspNowMessage message = {};
  message.id = sensorId;
  message.units = distanceUnits;
  message.distance = -1;
  if (sensor.latestDistance < 0 || (millis() - sensor.lastReceivedAt) >= SENSOR_TIMEOUT_MS) return message;

  float offset = sensor.latestDistance == LIDAR_CLEAR_CM * 10.0f ? 0.0f : distanceOffset;
  float distance = sensor.latestDistance / MILLIMETERS_PER_UNIT[distanceUnits] + offset;
  float encodedDistance = roundf(distance * 10.0f);
  if (encodedDistance < INT16_MIN || encodedDistance > INT16_MAX) {
    message.units = distanceUnits == UNITS_INCH || distanceUnits == UNITS_FT ? UNITS_FT : UNITS_M;
    distance *= MILLIMETERS_PER_UNIT[distanceUnits] / MILLIMETERS_PER_UNIT[message.units];
    encodedDistance = roundf(distance * 10.0f);
  }
  if (isfinite(encodedDistance) && encodedDistance >= INT16_MIN && encodedDistance <= INT16_MAX) {
    message.distance = (int16_t)encodedDistance;
  }
  return message;
}

// True only if the whole string is a finite number
bool parseStrictFloat(const String &s, float &out) {
  String t = s;
  t.trim();
  if (t.length() == 0) return false;
  char *end;
  float v = strtof(t.c_str(), &end);
  if (*end != '\0' || !isfinite(v)) return false;
  out = v;
  return true;
}

bool hasValidSavedWifiCredentials() {
  return wsid.length() > 0 && wsid != "Not Given" && wpass.length() >= 8;
}

void startStaConnect() {
  WiFi.begin(wsid.c_str(), wpass.c_str());
  lastStaRetryAttempt = millis();
}

void retryWifiStaConnection() {
  if (!hasValidSavedWifiCredentials() || WiFi.status() == WL_CONNECTED) return;
  if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) return;
  if (millis() - lastStaRetryAttempt >= staRetryInterval) {
    wifiStatusText = "AP only - searching for saved WiFi";
    startStaConnect();
  }
}

void applyWifiSettings() {
  WiFi.disconnect(false);
  wsid = preferences.getString("WIFI_SSID", "");
  wpass = preferences.getString("WIFI_PASS", "");
  localIP = "Not Connected";
  if (preferences.getString("WIFI_MODE", "") == "static") {
    IPAddress address, gateway, subnet, primaryDNS, secondaryDNS;
    address.fromString(preferences.getString("WIFI_IP", ""));
    gateway.fromString(preferences.getString("WIFI_GATE", ""));
    subnet.fromString(preferences.getString("WIFI_MASK", ""));
    primaryDNS.fromString(preferences.getString("WIFI_PDNS", ""));
    secondaryDNS.fromString(preferences.getString("WIFI_SDNS", ""));
    WiFi.config(address, gateway, subnet, primaryDNS, secondaryDNS);
  } else {
    WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  }
  if (hasValidSavedWifiCredentials()) {
    wifiStatusText = "Connecting to saved WiFi";
    startStaConnect();
  } else {
    wifiStatusText = "AP only - no WiFi configured";
  }
}

// Reads a request parameter without dereferencing a missing one
bool getParamStr(AsyncWebServerRequest *request, const char *name, bool post, String &out) {
  if (!request->hasParam(name, post)) return false;
  out = request->getParam(name, post)->value();
  return true;
}

// Setup and configuration endpoints use the Admin credentials
#define REQUIRE_AUTH(req) if (!(req)->authenticate(adminName.c_str(), adminPass.c_str())) return (req)->requestAuthentication()

void completeEspNowSend(bool success) {
  portENTER_CRITICAL(&readingsMutex);
  if (pendingSendSensor < 0) {
    portEXIT_CRITICAL(&readingsMutex);
    return;
  }
  EspNowSendState &send = sendStates[pendingSendSensor];
  send.attempted = true;
  send.success = success;
  if (success) {
    send.succeeded = true;
    send.succeededAt = esp_timer_get_time();
    espNowFails = 0;
    hasEverSucceeded = true;
  } else {
    if (espNowFails < 255) espNowFails++;
  }
  pendingSendSensor = -1;
  lastSendSuccess = success;
  lastSendTime = millis();
  portEXIT_CRITICAL(&readingsMutex);
}

// ESP-NOW send status callback (keep free of Serial prints inside Core 0 Wi-Fi task)
void onEspNowSend(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  completeEspNowSend(status == ESP_NOW_SEND_SUCCESS);
}

// Parse MAC address string (format: "AA:BB:CC:DD:EE:FF")
bool parseMacAddress(const String &macStr, uint8_t *mac) {
  if (macStr.length() != 17) return false; // AA:BB:CC:DD:EE:FF = 17 chars
  
  int parts[6];
  if (sscanf(macStr.c_str(), "%x:%x:%x:%x:%x:%x", 
             &parts[0], &parts[1], &parts[2], 
             &parts[3], &parts[4], &parts[5]) != 6) {
    return false;
  }
  
  for (int i = 0; i < 6; i++) {
    if (parts[i] < 0 || parts[i] > 255) return false;
    mac[i] = (uint8_t)parts[i];
  }
  return true;
}

// Initialize ESP-NOW
void initEspNow() {
  WiFi.setSleep(false);  // energy saving causes problems with ESP-Now messages
  
  if (esp_now_init() != ESP_OK) {
    DBG_PRINTLN("ESP-NOW initialization failed");
    return;
  }
  
  esp_now_register_send_cb(onEspNowSend);
  
  if (receiverMacStr.length() > 0 && parseMacAddress(receiverMacStr, receiverMacAddress)) {
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
    peerInfo.channel = 0;
    peerInfo.ifidx = WIFI_IF_STA;
    peerInfo.encrypt = false;
    
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      DBG_PRINTLN("Failed to add ESP-NOW peer");
      return;
    }
    DBG_PRINT("ESP-NOW initialized with receiver: ");
    DBG_PRINTLN(receiverMacStr);
  } else {
    DBG_PRINTLN("ESP-NOW initialized (no receiver MAC configured yet)");
  }
}

// Monitor SoftAP client connections to limit to one connected client
void WiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  // We only want one SoftAP connection. For basic security, we rely
  // on the AP password to limit who can change our configuration.
  switch (event) {
    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
      apConnected = false;
      DBG_PRINTLN("SoftAP client disconnected");
      break;
    case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
      apConnected = true;
      DBG_PRINTLN("SoftAP client connected");
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      localIP = WiFi.localIP().toString();
      wifiStatusText = "Connected to saved WiFi";
      Serial.printf("Connected to saved WiFi at %s on channel: %ld\n", localIP.c_str(), static_cast<long>(WiFi.channel()));
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      localIP = "Not Connected";
      if (hasValidSavedWifiCredentials()) wifiStatusText = "AP only - searching for saved WiFi";
      break;
    default:
      break;
  }
}
  
//####################################  BEGIN SETUP  ##################################
void setup() {
  Serial.begin(115200);  // USB CDC for debugging and logging
  initChipTemperature();
  
  Serial1.begin(115200, SERIAL_8N1, RX1_PIN, TX1_PIN);
  Serial2.begin(115200, SERIAL_8N1, RX2_PIN, TX2_PIN);  

  // connect to EEPROM storage
  if (!preferences.begin("config", false)) {
    Serial.println("Failed to initialize Preferences: Halting");
    while (1);
  }
  DBG_PRINTLN("Preferences initialized");

  // mount our file server for our static data and web pages
  if (!LittleFS.begin()) {
    Serial.println("An error has occurred while mounting LittleFS: Halting");
    while (1);
  }
  DBG_PRINTLN("LittleFS successfully mounted");

  // reset board to defaults if necessary (i.e. lost AP password)
  //  click EN/RESET button, then press and hold BOOT/GPIO0 button for 5 seconds
  //  careful with Adafruit Huzzah ESP32 breakout board, it does not come with 
  //  pull-up on GPIO0 like the Devkit V1 boards - you need to add it, or use INPUT_PULLUP.
  //  select the INPUT version below if you have an external pullup resistor.
  pinMode( 0, INPUT_PULLUP);
  //pinMode( 0, INPUT);
 
  Serial.println( "Hold \"BOOT\" button to reset board to defaults");
  delay(3000);
  if (digitalRead( 0) == LOW) { // button is pulled high on hardware, pressing it makes it low
    Serial.println( "Resetting, release \"BOOT\" button now");
    preferences.clear();
  }

  distanceOffset = preferences.getFloat("distanceOffset", distanceOffset);
  distanceUnits = preferences.getUChar("distanceUnits", UNITS_M);
  if (distanceUnits != UNITS_M && distanceUnits != UNITS_FT) distanceUnits = UNITS_M;

  ensureTF02At20Hz(Serial1, "Sensor 2");
  ensureTF02At20Hz(Serial2, "Sensor 3");
  
  DBG_PRINT("Retrieved Distance Offset: ");
  DBG_PRINT(distanceOffset);
  DBG_PRINTLN(DISTANCE_UNIT_NAMES[distanceUnits]);

  // retrieve EEPROM ESP-NOW receiver MAC address
  receiverMacStr = preferences.getString("receiverMac", "");
  if (receiverMacStr.length() > 0) {
    DBG_PRINT("Retrieved Receiver MAC: ");
    DBG_PRINTLN(receiverMacStr);
  } else {
    DBG_PRINTLN("No receiver MAC configured yet");
  }

  // Retrieve admin credentials (for web authentication and AP password)
  adminName = preferences.getString("ADMIN_NAME", DEFAULT_ADMIN_NAME);
  adminPass = preferences.getString("ADMIN_PASS", DEFAULT_ADMIN_PASSWORD);
  String apIp = preferences.getString("AP_IP", DEFAULT_AP_IP);
  if (adminName.isEmpty()) adminName = DEFAULT_ADMIN_NAME;
  
  // Generate fixed SoftAP SSID based on APP_NAME and MAC address
  uint8_t mac[6];
  if (esp_efuse_mac_get_default(mac) != ESP_OK) {
    Serial.println("Failed to read factory MAC for SoftAP SSID: Halting");
    while (1);
  }
  char macSuffix[sizeof("_0000")];
  snprintf(macSuffix, sizeof(macSuffix), "_%02X%02X",
           static_cast<unsigned>(mac[4]), static_cast<unsigned>(mac[5]));
  apSsid = String(APP_NAME) + macSuffix;

  DBG_PRINT("Access point SSID: ");
  DBG_PRINTLN(apSsid);
  DBG_PRINT("Access point PASSWORD: ");
  #ifdef HIDE_PASSWORDS
    DBG_PRINTLN( "*Hidden*");
  #else
    DBG_PRINTLN(adminPass);
  #endif
  DBG_PRINT("Access point ADDRESS: ");
  DBG_PRINTLN(apIp);

  // start our SoftAP with one allowed connection
  WiFi.onEvent(WiFiEvent);
  WiFi.mode(WIFI_AP_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_err_t apBandwidthResult = esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
  esp_err_t staBandwidthResult = esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20);
  if (apBandwidthResult != ESP_OK || staBandwidthResult != ESP_OK) {
    Serial.printf("Failed to set 20 MHz Wi-Fi bandwidth (AP=%d, STA=%d)\n",
                  static_cast<int>(apBandwidthResult), static_cast<int>(staBandwidthResult));
  } else {
    Serial.println("Wi-Fi bandwidth set to 20 MHz on AP and STA");
  }
  WiFi.softAPsetHostname(apSsid.c_str());
  if (!WiFi.softAP(apSsid.c_str(), adminPass.c_str(), 1, 0, 1))
  {
    Serial.println("SoftAP creation failed: Halting");
    while (1);
  }
  delay(100);

  IPAddress apIP;
  apIP.fromString(apIp);
  IPAddress NMask(255, 255, 255, 0);
  WiFi.softAPConfig(apIP, apIP, NMask);
  myIP = WiFi.softAPIP().toString();
  DBG_PRINT("SoftAP server started at: ");
  DBG_PRINTLN(myIP);

  // Initialize ESP-NOW for distance data transmission
  initEspNow();

  // HTML+Images server callbacks
  // handlers are evaluated in the order they are attached to the server.
  server.onNotFound([](AsyncWebServerRequest * request) {
    request -> send(404, "text/html", "<h1 align=\"center\">Oops! It's not here.</h1>");
  });

  server.on("/", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    if (LittleFS.exists("/index.html")) request -> send(LittleFS, "/index.html", "text/html");
    else request -> redirect("/setup");
  });

  server.on("/index.html", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    if (LittleFS.exists("/index.html")) request -> send(LittleFS, "/index.html", "text/html");
    else request -> redirect("/setup");
  });

  server.on("/readings", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    SuccessfulReading readings[SENSOR_COUNT];
    EspNowSendState sends[SENSOR_COUNT];
    portENTER_CRITICAL(&readingsMutex);
    int8_t pending = pendingSendSensor;
    for (size_t index = 0; index < SENSOR_COUNT; ++index) {
      readings[index] = lidarSensors[index].lastSuccessfulReading;
      sends[index] = sendStates[index];
    }
    portEXIT_CRITICAL(&readingsMutex);
    JSONVar data = JSON.parse("[]");
    for (size_t index = 0; index < SENSOR_COUNT; ++index) {
      JSONVar item;
      item["id"] = SENSOR_IDS[index];
      item["received"] = readings[index].received;
      item["send_status"] = receiverMacStr.length() == 0 ? "Not configured"
          : sends[index].attempted ? (sends[index].success ? "Success" : "Failed")
          : pending == (int8_t)index ? "Sending" : "Not sent";
      item["send_succeeded"] = sends[index].succeeded;
      if (sends[index].succeeded) {
        item["send_age_ms"] = (double)(esp_timer_get_time() - sends[index].succeededAt) / 1000.0;
      }
      if (readings[index].received) {
        item["value"] = readings[index].distance;
        item["units"] = DISTANCE_UNIT_NAMES[readings[index].units];
        item["age_ms"] = (double)(esp_timer_get_time() - readings[index].receivedAt) / 1000.0;
      }
      data[(int)index] = item;
    }
    AsyncWebServerResponse *response = request->beginResponse(200, "application/json", JSON.stringify(data));
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
  });

  server.on("/setup", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    request -> send(LittleFS, "/setup.html", "text/html");
  });

  server.on("/setup.html", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    request -> send(LittleFS, "/setup.html", "text/html");
  });

  // server callback button handlers
  server.on("/setupData", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    JSONVar data;
    data["default_pass"] = (adminPass == DEFAULT_ADMIN_PASSWORD);
    data["ver"] = String(VERSION);
    data["myIP"] = myIP;
    data["admin_name"] = adminName;
    data["distance_offset"] = String(distanceOffset, 6);
    data["units"] = DISTANCE_UNIT_NAMES[distanceUnits];
    data["receiver_mac"] = receiverMacStr;
    data["wifi_channel"] = WiFi.channel();
    float chipTemperature = readChipTemperature();
    if (isfinite(chipTemperature)) data["chip_temperature_c"] = (double)chipTemperature;
    else data["chip_temperature_c"] = nullptr;
    data["wifi_state"] = wifiStatusText;
    data["localIP"] = localIP;
    data["wsid"] = wsid;
    data["MAC"] = WiFi.softAPmacAddress();
    request -> send(200, "application/json", JSON.stringify(data));
  });

  server.on("/scanWifi", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    int count = WiFi.scanComplete();
    if (count == WIFI_SCAN_FAILED) {
      WiFi.scanNetworks(true);
      request -> send(202, "application/json", "{\"scanning\":true}");
      return;
    }
    if (count == WIFI_SCAN_RUNNING) {
      request -> send(202, "application/json", "{\"scanning\":true}");
      return;
    }
    JSONVar list = JSON.parse("[]");
    for (int index = 0; index < count; ++index) {
      JSONVar network;
      network["rssi"] = WiFi.RSSI(index);
      network["ssid"] = WiFi.SSID(index);
      network["bssid"] = WiFi.BSSIDstr(index);
      network["channel"] = WiFi.channel(index);
      network["secure"] = (int)WiFi.encryptionType(index);
      list[index] = network;
    }
    WiFi.scanDelete();
    request -> send(200, "application/json", JSON.stringify(list));
  });

  server.on("/connectBtnFunction", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    String ssid, pass, mode;
    if (!getParamStr(request, "wifi_ssid", true, ssid) || !getParamStr(request, "wifi_pass", true, pass)
        || !getParamStr(request, "wifi_mode", true, mode)) {
      request -> send(400, "text/plain", "missing parameter");
      return;
    }
    if (ssid.length() == 0 || ssid.length() > 32 || pass.length() < 8 || pass.length() > 63
        || (mode != "dhcp" && mode != "static")) {
      request -> send(400, "text/plain", "Invalid SSID, WPA password (8-63 characters), or WiFi mode.");
      return;
    }
    const char* parameters[] = {"txtipadd", "net_m", "g_add", "p_dns", "s_dns"};
    const char* keys[] = {"WIFI_IP", "WIFI_MASK", "WIFI_GATE", "WIFI_PDNS", "WIFI_SDNS"};
    String addresses[5];
    if (mode == "static") {
      for (size_t index = 0; index < 5; ++index) {
        getParamStr(request, parameters[index], true, addresses[index]);
        IPAddress address;
        if ((index < 4 || addresses[index].length() > 0) && !address.fromString(addresses[index])) {
          request -> send(400, "text/plain", "Invalid static network address.");
          return;
        }
      }
      for (size_t index = 0; index < 5; ++index) preferences.putString(keys[index], addresses[index]);
    }
    preferences.putString("WIFI_SSID", ssid);
    preferences.putString("WIFI_PASS", pass);
    preferences.putString("WIFI_MODE", mode);
    wifiApplyPending = true;
    request -> send(200, "text/plain", "ok");
  });

  server.on("/espNowStatus", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    JSONVar data;
    unsigned long elapsed = millis() - lastSendTime;
    if (elapsed > 2147483647UL) elapsed = 0;  // handle millis() overflow
    data["lastSendTime"] = elapsed;
    data["lastSendSuccess"] = lastSendSuccess;
    request -> send(200, "application/json", JSON.stringify(data));
  });

  server.on("/applyBtnFunction", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    DBG_PRINTLN("Assigning Admin credentials and AP configuration");
    String adminNameStr, adminPassStr, txtaplan;
    if (!getParamStr(request, "admin_name", true, adminNameStr) || !getParamStr(request, "admin_pass", true, adminPassStr)
      || !getParamStr(request, "txtaplan", true, txtaplan)) {
      request -> send(400, "text/plain", "missing parameter");
      return;
    }
    if (adminNameStr.length() > 0) {
      preferences.putString("ADMIN_NAME", adminNameStr);
      adminName = adminNameStr;
      DBG_PRINT("Writing Admin Name :: ");
      DBG_PRINTLN(adminNameStr);
    }
    // WPA2 passwords must be 8 or more characters. SoftAP will fail if fewer.
    if (adminPassStr.length() > 7) {
      preferences.putString("ADMIN_PASS", adminPassStr);
      adminPass = adminPassStr;
      DBG_PRINT("Writing Admin/AP Password :: ");
      #ifdef HIDE_PASSWORDS
        DBG_PRINTLN("*Hidden*");
      #else
        DBG_PRINTLN(adminPassStr);
      #endif
    } else {
      DBG_PRINT("New Admin/AP Password, \"");
      DBG_PRINT(adminPassStr);
      DBG_PRINTLN("\", too short, not saved");
    }
    if (txtaplan.length() > 0) {
      preferences.putString("AP_IP", txtaplan);
      DBG_PRINT("Writing AP IP :: ");
      DBG_PRINTLN(txtaplan);
    }
    request -> send(200, "text/plain", "ok");
  });

  server.on("/setReceiverMac", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    DBG_PRINTLN("Setting ESP-NOW receiver MAC address");
    String newMacStr;
    if (!getParamStr(request, "receiver_mac", true, newMacStr)) {
      request -> send(400, "text/plain", "missing receiver_mac parameter");
      return;
    }

    uint8_t tempMac[6];
    if (!parseMacAddress(newMacStr, tempMac)) {
      request -> send(400, "text/plain", "Invalid MAC address format. Use: AA:BB:CC:DD:EE:FF");
      return;
    }


    // Try to remove old peer if it exists
    if (receiverMacStr.length() > 0) {
      esp_now_del_peer(receiverMacAddress);
    }

    receiverMacStr = newMacStr;
    memcpy(receiverMacAddress, tempMac, 6);
    preferences.putString("receiverMac", receiverMacStr);
    hasEverSucceeded = false;
    espNowFails = 0;

    // Add new peer
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
    peerInfo.channel = 0;
    peerInfo.ifidx = WIFI_IF_STA;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      request -> send(500, "text/plain", "Failed to add ESP-NOW peer");
      return;
    }

    DBG_PRINT("ESP-NOW receiver MAC set to: ");
    DBG_PRINTLN(receiverMacStr);
    request -> send(200, "text/plain", "ok");
  });

  server.on("/applyOffsetFunction", WebRequestMethod::HTTP_GET, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    DBG_PRINTLN("Assigning Calibration values");
    String sOffset, sUnits;
    if (!getParamStr(request, "distance_offset", false, sOffset)
        || !getParamStr(request, "units", false, sUnits)) {
      request -> send(400, "text/plain", "missing parameter");
      return;
    }
    uint8_t newUnits = UNITS_M;
    while (newUnits <= UNITS_FT && sUnits != DISTANCE_UNIT_NAMES[newUnits]) ++newUnits;
    if (newUnits > UNITS_FT) {
      request -> send(400, "text/plain", "Units must be m or ft.");
      return;
    }

    float newOffset;
    if (!parseStrictFloat(sOffset, newOffset)) {
      request -> send(400, "text/plain", "Distance offset must be a number.");
      return;
    }

    distanceOffset = newOffset;
    distanceUnits = newUnits;
    preferences.putFloat("distanceOffset", distanceOffset);
    preferences.putUChar("distanceUnits", distanceUnits);
    
    DBG_PRINT("Calibration set - Distance Offset: ");
    DBG_PRINT(distanceOffset);
    DBG_PRINTLN(DISTANCE_UNIT_NAMES[distanceUnits]);
    
    request -> send(200, "text/plain", "ok");
  });

  server.on("/rebootBtnFunction", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    DBG_PRINTLN( "Requesting Restart");
    if (request->hasParam("reboot_btn", true) && request -> getParam("reboot_btn", true) -> value() == "reboot_device") {
      DBG_PRINTLN("restarting device");
      request -> send(200, "text/plain", "ok");
      // handle rebooting in the loop() - watchdog gets upset if we block with Delay() here.
      bootStart = millis();
    } else {
      request -> send(400, "text/plain", "bad request");
    }
  });

  server.on("/resetBtnFunction", WebRequestMethod::HTTP_POST, [](AsyncWebServerRequest * request) {
    REQUIRE_AUTH(request);
    DBG_PRINTLN( "Requesting Reset");
    if (request->hasParam("reset_btn", true) && request -> getParam("reset_btn", true) -> value() == "reset_device") {
      preferences.clear();
      DBG_PRINTLN("EEPROM cleared");
      request -> send(200, "text/plain", "ok");
    } else {
      request -> send(400, "text/plain", "bad request");
    }
  });

  // Only serve the public asset folders here
  server.serveStatic("/images", LittleFS, "/images");
  events.onConnect([](AsyncEventSourceClient * client) {
    client -> send("hello!", NULL, millis(), 1000);
  });
  server.addHandler(&events);
  
  WiFi.setAutoReconnect(true);
  applyWifiSettings();

  server.begin(); // start the webserver for the Access Point and Station
  
  // start the OTA service using our admin credentials
  ElegantOTA.begin(&server, adminName.c_str(), adminPass.c_str());

  Serial.println("Startup complete");
}

//####################################  BEGIN LOOP  ##################################
void loop() {
  ElegantOTA.loop();
  
  if (wifiApplyPending) {
    wifiApplyPending = false;
    applyWifiSettings();
  }
  retryWifiStaConnection();
  
  if (bootStart != 0) {
    // received a reboot request from the setup page
    if ((millis() - bootStart) > bootDelay) {
      ESP.restart();
    }
  }
  
  updateSensorData(Serial1, lidarSensors[0]);
  updateSensorData(Serial2, lidarSensors[1]);
  
  portENTER_CRITICAL(&readingsMutex);
  bool pending = pendingSendSensor >= 0;
  unsigned long pendingSince = sendPendingSince;
  portEXIT_CRITICAL(&readingsMutex);

  // Clear stuck pending flag if Wi-Fi driver dropped a TX callback (> 500ms)
  if (pending && (millis() - pendingSince > 500)) {
    completeEspNowSend(false);
    pending = false;
  }

  // Boot-loop-proof ESP-NOW watchdog
  if (receiverMacStr.length() > 0 && hasValidSavedWifiCredentials()
      && hasEverSucceeded && espNowFails >= 10
      && millis() > 120000 && !apConnected) {
    Serial.println("ESP-NOW radio stalled after 10 consecutive failures; restarting...");
    delay(100);
    ESP.restart();
  }

  if (!pending && (millis() - lastPushTime) >= ESPDelay / SENSOR_COUNT) {
    lastPushTime = millis();
    
    if (receiverMacStr.length() > 0) {
      EspNowMessage msg = getDistanceMessage(SENSOR_IDS[nextSensor], lidarSensors[nextSensor]);
      
      portENTER_CRITICAL(&readingsMutex);
      pendingSendSensor = nextSensor;
      sendPendingSince = millis();
      portEXIT_CRITICAL(&readingsMutex);
      esp_err_t result = esp_now_send(receiverMacAddress, (uint8_t *)&msg, sizeof(msg));
      if (result != ESP_OK) {
        completeEspNowSend(false);
        DBG_PRINTF("ESP-NOW sensor %u send failed: %s (0x%X)\n", msg.id, esp_err_to_name(result), (unsigned int)result);
      } else {
        DBG_PRINTF("ESP_NOW sensor %u: ", msg.id);
        DBG_PRINT(msg.distance / 10.0f);
        DBG_PRINT(" ");
        DBG_PRINT(DISTANCE_UNIT_NAMES[msg.units]);
        DBG_PRINTLN("");
      }
    }
    nextSensor = (nextSensor + 1) % SENSOR_COUNT;
  }
}
