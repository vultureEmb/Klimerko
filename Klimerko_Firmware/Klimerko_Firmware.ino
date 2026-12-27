/*  ------------------------------------------- Project "KLIMERKO" ---------------------------------------------
 *  Citizen Air Quality measuring device with cloud monitoring, built at https://descon.me for the whole world.
 *  Programmed, built and maintained by Vanja Stanic // www.vanjastanic.com
 *  ------------------------------------------------------------------------------------------------------------
 *  This is a continued effort from https://descon.me/2018/winning-product/
 *  Supported by ISOC (Internet Society, Belgrade Chapter) // https://isoc.rs
 *  IoT Cloud Services and Communications SDK by AllThingsTalk // www.allthingstalk.com/
 *  3D Case for the device designed and manufactured by Dusan Nikic // nikic.dule@gmail.com
 *  ------------------------------------------------------------------------------------------------------------
 *  This sketch is downloaded from https://github.com/DesconBelgrade/Klimerko
 *  Head over there to read instructions and more about the project.
 *  Do not change anything in here unless you know what you're doing. Just upload this sketch to your device.
 *  You'll configure your WiFi and Cloud credentials once the sketch is uploaded to the device by 
 *  pressing the FLASH button on the NodeMCU for 2 seconds and connecting to Klimerko using any WiFi-enabled device.
 *  ------------------------------------------------------------------------------------------------------------
 *  Textual Air Quality Scale is based on PM10 criteria defined by RS Government (http://www.amskv.sepa.gov.rs/kriterijumi.php)
 *  Excellent (0-20), Good (21-40), Acceptable (41-50), Polluted (51-100), Very Polluted (Over 100)
 */

#include "src/pmsLibrary/PMS.h"
#include "src/movingAvg/movingAvg.h"
#include "src/WiFiManager/WiFiManager.h"
#include "src/PubSubClient/PubSubClient.h"
#include "src/ArduinoJson-v6.18.5.h"
#include <SoftwareSerial.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClientSecure.h>
#include <EEPROM.h>

#define BUTTON_PIN     0
#define pmsTX          D5
#define pmsRX          D6

// ------------------------- Device -----------------------------------------------------
String         firmwareVersion         = "2.1.1";
const char*    firmwareVersionPortal   = "<p>Firmware Version: 2.1.1</p>";
char           klimerkoID[32];

// -------------------------- WiFi ------------------------------------------------------
const int      wifiReconnectInterval   = 60;
bool           wifiConnectionLost      = true;
unsigned long  wifiReconnectLastAttempt;

// ------------------- WiFi Configuration Portal ----------------------------------------
char const     *wifiConfigPortalPassword = "ConfigMode"; // Password for WiFi Configuration Portal WiFi Network
const int      wifiConfigTimeout         = 1800;         // Seconds before WiFi Configuration expires
unsigned long  wifiConfigActiveSince;

// -------------------------- MQTT ------------------------------------------------------
const char*    MQTT_SERVER             = "api.allthingstalk.io";
const uint16_t MQTT_PORT               = 1883;
const char*    MQTT_PASSWORD           = "arbitrary";
uint16_t       MQTT_MAX_MESSAGE_SIZE   = 2048;
char           deviceId[32], deviceToken[64];

const int      mqttReconnectInterval   = 30; // Seconds between retries
bool           mqttConnectionLost      = true;
unsigned long  mqttReconnectLastAttempt;

char*          PM1_ASSET               = "pm1";
char*          PM2_5_ASSET             = "pm2-5";
char*          PM10_ASSET              = "pm10";
char*          AQ_ASSET                = "air-quality";
char*          TEMPERATURE_ASSET       = "temperature";
char*          HUMIDITY_ASSET          = "humidity";
char*          PRESSURE_ASSET          = "pressure";
char*          INTERVAL_ASSET          = "interval";
char*          FIRMWARE_ASSET          = "firmware";
char*          WIFI_SIGNAL_ASSET       = "wifi-signal";
char*          LOCATION_ASSET          = "location";
char*          PM_CORRECTION_ASSET     = "pm-correction";

// -------------------------- BUTTON ------------------------------------------------------
const int      buttonLongPressTime     = 15000; // (milliseconds) Everything above this is considered a long press
const int      buttonMediumPressTime   = 1000;  // (milliseconds) Everything above this and below long press time is considered a medium press
const int      buttonShortPressTime    = 50;    // (milliseconds) Everything above this and below medium press time is considered a short press
unsigned long  buttonPressedTime       = 0;
unsigned long  buttonReleasedTime      = 0;
bool           buttonPressed           = false;
bool           buttonLongPressDetected = false;
int            buttonLastState         = HIGH;
int            buttonCurrentState;

// -------------------------- LED ---------------------------------------------------------
bool           ledState                = false;
bool           ledSuccessBlink         = false;
const int      ledBlinkInterval        = 1000;  // (milliseconds) How often to blink LED when there's no connection
unsigned long  ledLastUpdate;

// --------------------- SENSORS (GENERAL) ------------------------------------------------
uint8_t        dataPublishInterval     = 15;    // [MINUTES] Default sensor data sending interval
const uint8_t  sensorAverageSamples    = 10;    // Number of samples used to average values from sensors
const int      sensorRetriesUntilConsideredOffline = 3;
bool           dataPublishFailed       = false; // Keeps track if a payload has failed to send so we can retry
unsigned long  sensorReadTime, dataPublishTime;

// -------------------------- PMS7003 -----------------------------------------------------
const uint8_t  pmsWakeBefore           = 30;    // [SECONDS] Seconds PMS sensor should be active before reading it
bool           pmsSensorOnline         = true;
int            pmsSensorRetry          = 0;
bool           pmsNoSleep              = false;
bool           pmsWoken                = false;
const char     *airQuality, *airQualityRaw;
int            avgPM1, avgPM25, avgPM10;

// -------------------------- WEATHER (Open-Meteo API) ------------------------------------
// Temperature, humidity and pressure come from a public weather API for the device's coordinates
// and are used to correct PM readings (humidity growth of particles, temperature/pressure normalization).
const char*    WEATHER_HOST            = "api.open-meteo.com";
const uint32_t weatherRefreshInterval  = 600000; // [MILLISECONDS] How often to refresh weather data (10 minutes)
bool           weatherAvailable        = false;
unsigned long  weatherLastAttempt      = 0;
bool           weatherAttempted        = false;
float          locationLatitude        = NAN;
float          locationLongitude       = NAN;
char           locationLatitudeChar[12];              // Used for WiFi Configuration Portal and memory
char           locationLongitudeChar[12];             // Used for WiFi Configuration Portal and memory
float          weatherTemperature, weatherHumidity, weatherPressure;

// -------------------------- MEMORY -----------------------------------------------------
const uint16_t EEPROM_attStartAddress  = 0;
const uint16_t EEPROMsize              = 256;

// -------------------------- OBJECTS -----------------------------------------------------
WiFiManager wm;
WiFiManagerParameter portalDeviceID("device_id", "AllThingsTalk Device ID", deviceId, 32);
WiFiManagerParameter portalDeviceToken("device_token", "AllThingsTalk Device Token", deviceToken, 64);
WiFiManagerParameter portalLatitude("latitude", "Latitude (e.g. 44.8125)", locationLatitudeChar, 12);
WiFiManagerParameter portalLongitude("longitude", "Longitude (e.g. 20.4612)", locationLongitudeChar, 12);
WiFiManagerParameter portalDisplayFirmwareVersion(firmwareVersionPortal);
WiFiManagerParameter portalDisplayCredits("Firmware Designed and Developed by Vanja Stanic");
WiFiClient networkClient;
PubSubClient mqtt(networkClient);
SoftwareSerial pmsSerial(pmsTX, pmsRX);
PMS pms(pmsSerial);
PMS::DATA data;
movingAvg pm1(sensorAverageSamples);
movingAvg pm25(sensorAverageSamples);
movingAvg pm10(sensorAverageSamples);

void sensorLoop() { // Reads and publishes sensor data and wakes up pms sensor in predefined intervals
  // Check if it's time to wake up PMS7003
  if (millis() - sensorReadTime >= readIntervalMillis() - (pmsWakeBefore * 1000) && !pmsWoken && pmsSensorOnline) {
    Serial.println("[PMS] Now waking up Air Quality Sensor");
    pmsPower(true);
  }
  
  // Read sensor data
  if (millis() - sensorReadTime >= readIntervalMillis()) {
    sensorReadTime = millis();
    readSensorData();
  }

  // Send average sensor data
  if (millis() - dataPublishTime >= dataPublishInterval * 60000) {
    if (!wifiConnectionLost) {
      if (!mqttConnectionLost) {
        dataPublishFailed = false;
        dataPublishTime = millis();
        publishSensorData();
      } else {
        if (!dataPublishFailed) {
          Serial.println("[DATA] Can't send sensor data because Klimerko is not connected to AllThingsTalk");
          dataPublishFailed = true;
        }
      }
    } else {
      if (!dataPublishFailed) {
        Serial.println("[DATA] Can't send sensor data because Klimerko is not connected to WiFi");
        dataPublishFailed = true;
      }
    }
  }
}

void readSensorData() {
  Serial.println("------------------------------DATA------------------------------");
  readWeather();
  readPMS();
  Serial.println("----------------------------------------------------------------");
  if (!pmsNoSleep && pmsSensorOnline) {
    Serial.print("[PMS] Air Quality Sensor will sleep until ");
    Serial.print(pmsWakeBefore);
    Serial.println(" seconds before next reading.");
    pmsPower(false);
  }
}

void publishSensorData() {
  char JSONmessageBuffer[768];
  DynamicJsonDocument doc(768);
  if (pmsSensorOnline) {
    JsonObject airQualityJson = doc.createNestedObject(AQ_ASSET);
    airQualityJson["value"] = airQuality;
    JsonObject pm1Json = doc.createNestedObject(PM1_ASSET);
    pm1Json["value"] = avgPM1;
    JsonObject pm25Json = doc.createNestedObject(PM2_5_ASSET);
    pm25Json["value"] = avgPM25;
    JsonObject pm10Json = doc.createNestedObject(PM10_ASSET);
    pm10Json["value"] = avgPM10;
  } else {
    Serial.println("[DATA] Won't send Air Quality Sensor (PMS7003) data because it seems to be offline.");
  }
  if (weatherAvailable) {
    JsonObject temperatureJson = doc.createNestedObject(TEMPERATURE_ASSET);
    temperatureJson["value"] = weatherTemperature;
    JsonObject humidityJson = doc.createNestedObject(HUMIDITY_ASSET);
    humidityJson["value"] = weatherHumidity;
    JsonObject pressureJson = doc.createNestedObject(PRESSURE_ASSET);
    pressureJson["value"] = weatherPressure;
  } else {
    Serial.println("[DATA] Won't send Temperature/Humidity/Pressure because weather data is not available.");
  }
  JsonObject correctionJson = doc.createNestedObject(PM_CORRECTION_ASSET);
  correctionJson["value"] = pmCorrectionFactor();
  addLocation(doc);
  JsonObject firmwareJson = doc.createNestedObject(FIRMWARE_ASSET);
  firmwareJson["value"] = firmwareVersion;
  JsonObject wifiJson = doc.createNestedObject(WIFI_SIGNAL_ASSET);
  wifiJson["value"] = wifiSignal();
  serializeJson(doc, JSONmessageBuffer);

  char topic[128];
  snprintf(topic, sizeof topic, "%s%s%s", "device/", deviceId, "/state");
  mqtt.publish(topic, JSONmessageBuffer, false);
  Serial.print("[DATA] Published sensor data to AllThingsTalk: ");
  Serial.println(JSONmessageBuffer);
}

void readPMS() { // Function that reads data from the PMS7003
  while (pmsSerial.available()) { pmsSerial.read(); }
  pms.requestRead(); // Now get the real data
  
  if (pms.readUntil(data)) {
    float correction = pmCorrectionFactor();
    int PM1 = round(data.PM_AE_UG_1_0 * correction);
    int PM2_5 = round(data.PM_AE_UG_2_5 * correction);
    int PM10 = round(data.PM_AE_UG_10_0 * correction);

    avgPM1 = pm1.reading(PM1);
    avgPM25 = pm25.reading(PM2_5);
    avgPM10 = pm10.reading(PM10);

    // Assign a text value of how good the air is based on current value
    // http://www.amskv.sepa.gov.rs/kriterijumi.php
    if (PM10 <= 20) {
      airQualityRaw = "Excellent";
    } else if (PM10 >= 21 && PM10 <= 40) {
      airQualityRaw = "Good";
    } else if (PM10 >= 41 && PM10 <= 50) {
      airQualityRaw = "Acceptable";
    } else if (PM10 >= 51 && PM10 <= 100) {
      airQualityRaw = "Polluted";
    } else if (PM10 > 100) {
      airQualityRaw = "Very Polluted";
    }

    // Assign a text value of how good the air is based on average value
    // http://www.amskv.sepa.gov.rs/kriterijumi.php
    if (avgPM10 <= 20) {
      airQuality = "Excellent";
    } else if (avgPM10 >= 21 && avgPM10 <= 40) {
      airQuality = "Good";
    } else if (avgPM10 >= 41 && avgPM10 <= 50) {
      airQuality = "Acceptable";
    } else if (avgPM10 >= 51 && avgPM10 <= 100) {
      airQuality = "Polluted";
    } else if (avgPM10 > 100) {
      airQuality = "Very Polluted";
    }

    // Print via SERIAL
    Serial.print("Air Quality is ");
    Serial.print(airQualityRaw);
    Serial.print(" (Average: ");
    Serial.print(airQuality);
    Serial.println(")");
    Serial.print("PM correction:  x");
    Serial.println(correction);
    Serial.print("PM 1:          ");
    Serial.print(PM1);
    Serial.print(" µg/m³ (Average: ");
    Serial.print(avgPM1);
    Serial.println(")");
    Serial.print("PM 2.5:        ");
    Serial.print(PM2_5);
    Serial.print(" µg/m³ (Average: ");
    Serial.print(avgPM25);
    Serial.println(")");
    Serial.print("PM 10:         ");
    Serial.print(PM10);
    Serial.print(" µg/m³ (Average: ");
    Serial.print(avgPM10);
    Serial.println(")");

    pmsSensorRetry = 0;
    if (!pmsSensorOnline) {
      pmsSensorOnline = true;
      Serial.println("[PMS] Air Quality Sensor (PMS7003) seems to be back online!");
    }
  } else {
    if (pmsSensorOnline) {
      Serial.println("[PMS] Air Quality Sensor (PMS7003) returned no data on data request this time.");
      pmsSensorRetry++;
      if (pmsSensorRetry > sensorRetriesUntilConsideredOffline) {
        pmsSensorOnline = false;
        Serial.println("[PMS] Air Quality Sensor (PMS7003) seems to be offline!");
        pm1.reset();
        pm25.reset();
        pm10.reset();
        initPMS();
      }
    } else {
      Serial.println("[PMS] Air Quality Sensor (PMS7003) is offline.");
      initPMS();
    }
  }
}

void addLocation(JsonDocument& doc) { // Adds configured device coordinates as AllThingsTalk geolocation asset
  if (isnan(locationLatitude) || isnan(locationLongitude)) return;
  JsonObject locationJson = doc.createNestedObject(LOCATION_ASSET);
  JsonObject value = locationJson.createNestedObject("value");
  value["latitude"] = locationLatitude;
  value["longitude"] = locationLongitude;
}

void readWeather() { // Fetches temperature, humidity and pressure for the configured coordinates from Open-Meteo
  if (isnan(locationLatitude) || isnan(locationLongitude)) {
    if (!weatherAttempted) {
      Serial.println("[WEATHER] Latitude/Longitude not set. Set them in WiFi Configuration Portal to enable weather correction.");
      weatherAttempted = true;
    }
    return;
  }
  if (wifiConnectionLost) return;
  if (weatherAttempted && millis() - weatherLastAttempt < weatherRefreshInterval) return;
  weatherAttempted = true;
  weatherLastAttempt = millis();

  char url[256];
  snprintf(url, sizeof url, "https://%s/v1/forecast?latitude=%.4f&longitude=%.4f&current=temperature_2m,relative_humidity_2m,surface_pressure", WEATHER_HOST, locationLatitude, locationLongitude);
  BearSSL::WiFiClientSecure client;
  client.setInsecure(); // Public, non-sensitive data
  client.setTimeout(8000);
  HTTPClient http;
  if (http.begin(client, url)) {
    int code = http.GET();
    if (code == HTTP_CODE_OK) {
      StaticJsonDocument<128> filter;
      filter["current"]["temperature_2m"] = true;
      filter["current"]["relative_humidity_2m"] = true;
      filter["current"]["surface_pressure"] = true;
      StaticJsonDocument<256> doc;
      DeserializationError err = deserializeJson(doc, http.getString(), DeserializationOption::Filter(filter));
      JsonObject current = doc["current"];
      if (!err && current.containsKey("temperature_2m") && current.containsKey("relative_humidity_2m") && current.containsKey("surface_pressure")) {
        weatherTemperature = current["temperature_2m"];
        weatherHumidity    = current["relative_humidity_2m"];
        weatherPressure    = current["surface_pressure"];
        weatherAvailable   = true;
        Serial.print("Weather (API): ");
        Serial.print(weatherTemperature);
        Serial.print("°C, ");
        Serial.print(weatherHumidity);
        Serial.print(" %, ");
        Serial.print(weatherPressure);
        Serial.println(" mbar");
      } else {
        Serial.println("[WEATHER] Could not parse weather response.");
      }
    } else {
      Serial.print("[WEATHER] Request failed, HTTP code: ");
      Serial.println(code);
    }
    http.end();
  } else {
    Serial.println("[WEATHER] Could not start HTTP request.");
  }
}

// Corrects PM concentrations using weather data. Humidity: removes hygroscopic particle growth (kappa-Kohler, kappa=0.4).
// Temperature/pressure: normalizes ambient concentration to reference conditions (20°C, 1013.25 mbar).
float pmCorrectionFactor() {
  if (!weatherAvailable) return 1.0;
  float rh = constrain(weatherHumidity, 0.0, 95.0) / 100.0;
  float humidityFactor = 1.0 / (1.0 + (0.4 / 1.65) / (rh > 0.0 ? (1.0 / rh - 1.0) : 1e6));
  float tempK = weatherTemperature + 273.15;
  float normalizationFactor = (1013.25 / weatherPressure) * (tempK / 293.15);
  return humidityFactor * normalizationFactor;
}

void pmsPower(bool state) { // Controls sleep state of PMS sensor
  if (state) {
    pms.wakeUp();
    pms.passiveMode();
    pmsWoken = true;
  } else {
    pmsSerial.flush();
    unsigned long now = millis();
    while(millis() < now + 100);
    pmsWoken = false;
    pms.sleep();
  }
}
 
void changeInterval(int interval) { // Changes sensor data reporting interval
  if (interval > 5 && interval <= 60) {
    dataPublishInterval = interval;
    pmsNoSleep = false;
    Serial.print("[DATA] Device reporting interval set to ");
    Serial.print(interval);
    Serial.println(" minutes");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    publishDiagnosticData();
  } else if (interval <= 1) {
    dataPublishInterval = 1;
    pmsNoSleep = true;
    pmsPower(true);
    Serial.println("[DATA] Reporting interval set to 1 minute (minimum).");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    Serial.println("[DATA] This prevents sleeping of Air Quality Sensor and reduces its lifespan.");
    publishDiagnosticData();
  } else if (interval <= 5) {
    dataPublishInterval = interval;
    pmsNoSleep = true;
    pmsPower(true);
    Serial.print("[DATA] Device reporting interval set to ");
    Serial.print(interval);
    Serial.println(" minutes");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    Serial.println("[DATA] This prevents sleeping of Air Quality Sensor and reduces its lifespan.");
    publishDiagnosticData();
  } else if (interval >= 60) {
    dataPublishInterval = 60;
    pmsNoSleep = false;
    Serial.print("[DATA] Device reporting interval set to ");
    Serial.print(dataPublishInterval);
    Serial.println(" minutes");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    publishDiagnosticData();
  }
}

void publishDiagnosticData() { // Publishes diagnostic data to AllThingsTalk
  if (!wifiConnectionLost) {
    if (!mqttConnectionLost) {
      char JSONmessageBuffer[384];
      DynamicJsonDocument doc(384);
      JsonObject dataPublishIntervalJson = doc.createNestedObject(INTERVAL_ASSET);
      dataPublishIntervalJson["value"] = dataPublishInterval;
      JsonObject firmwareJson = doc.createNestedObject(FIRMWARE_ASSET);
      firmwareJson["value"] = firmwareVersion;
      JsonObject wifiJson = doc.createNestedObject(WIFI_SIGNAL_ASSET);
      wifiJson["value"] = wifiSignal();
      addLocation(doc);
      serializeJson(doc, JSONmessageBuffer);
    
      char topic[256];
      snprintf(topic, sizeof topic, "%s%s%s", "device/", deviceId, "/state");
      mqtt.publish(topic, JSONmessageBuffer, false);
      Serial.print("[DATA] Published diagnostic data to AllThingsTalk: ");
      Serial.println(JSONmessageBuffer);
    } else {
      Serial.println("[DATA] Can't send diagnostic data because Klimerko is not connected to AllThingsTalk");
    }
  } else {
    Serial.println("[DATA] Can't send diagnostic data because Klimerko is not connected to WiFi");
  }
}

unsigned long readIntervalMillis() {
  unsigned long result = (dataPublishInterval * 60000) / sensorAverageSamples;
  return result;
}

int readIntervalSeconds() {
  int result = (dataPublishInterval * 60) / sensorAverageSamples;
  return result;
}

void restoreData() { // Restores AllThingsTalk credentials from EEPROM as well as device coordinates
  char okCreds[2+1];
  char okLocation[2+1];
  const uint16_t locStart = EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken)+sizeof(okCreds);
  EEPROM.begin(EEPROMsize);
  EEPROM.get(EEPROM_attStartAddress, deviceId);
  EEPROM.get(EEPROM_attStartAddress+sizeof(deviceId), deviceToken);
  EEPROM.get(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken), okCreds);
  EEPROM.get(locStart, locationLatitudeChar);
  EEPROM.get(locStart+sizeof(locationLatitudeChar), locationLongitudeChar);
  EEPROM.get(locStart+sizeof(locationLatitudeChar)+sizeof(locationLongitudeChar), okLocation);
  EEPROM.end();
  if (String(okCreds) != String("OK")) {
    deviceId[0] = 0;
    deviceToken[0] = 0;
    Serial.println("[MEMORY] AllThingsTalk Device ID: Nothing in Memory");
  } else {
    Serial.print("[MEMORY] AllThingsTalk Device ID: ");
    Serial.println(deviceId);
  }
  if (String(okLocation) != String("OK")) {
    locationLatitudeChar[0] = 0;
    locationLongitudeChar[0] = 0;
    Serial.println("[MEMORY] Location: Nothing in Memory");
  } else {
    locationLatitudeChar[sizeof(locationLatitudeChar)-1] = 0;
    locationLongitudeChar[sizeof(locationLongitudeChar)-1] = 0;
    locationLatitude = atof(locationLatitudeChar);
    locationLongitude = atof(locationLongitudeChar);
    Serial.print("[MEMORY] Location: ");
    Serial.print(locationLatitudeChar);
    Serial.print(", ");
    Serial.println(locationLongitudeChar);
  }
  portalLatitude.setValue(locationLatitudeChar, sizeof(locationLatitudeChar));
  portalLongitude.setValue(locationLongitudeChar, sizeof(locationLongitudeChar));
}

void saveData() { // Saves new ATT credentials in memory and connects to AllThingsTalk
  Serial.println("[MEMORY] Saving data in persistent memory...");
  bool deviceIdCanBeSaved = false;
  bool deviceTokenCanBeSaved = false;
  bool locationCanBeSaved = false;

  if (sizeof(portalDeviceID.getValue()) >= sizeof(deviceId)) {
    Serial.print("[MEMORY] Won't save Device ID '");
    Serial.print(portalDeviceID.getValue());
    Serial.println("' because it's too long");
  } else if (String(portalDeviceID.getValue()) == "") {
    Serial.println("[MEMORY] Won't save Device ID because it's empty.");
  } else if (String(portalDeviceID.getValue()) == String(deviceId)) {
    Serial.print("[MEMORY] Won't save Device ID '");
    Serial.print(portalDeviceID.getValue());
    Serial.println("' because it's the same as the current one.");
  } else {
    sprintf(deviceId, "%s", portalDeviceID.getValue());
    Serial.print("[MEMORY] Saving Device ID: ");
    Serial.println(deviceId);
    deviceIdCanBeSaved = true;
  }

  if (sizeof(portalDeviceToken.getValue()) >= sizeof(deviceToken)) {
    Serial.print("[MEMORY] Won't save Device Token '");
    Serial.print(portalDeviceToken.getValue());
    Serial.println("' because it's too long");
  } else if (String(portalDeviceToken.getValue()) == "") {
    Serial.println("[MEMORY] Won't save Device Token because it's empty.");
  } else if (String(portalDeviceToken.getValue()) == String(deviceToken)) {
    Serial.print("[MEMORY] Won't save Device Token '");
    Serial.print(portalDeviceToken.getValue());
    Serial.println("' because it's the same as the current one.");
  } else {
    sprintf(deviceToken, "%s", portalDeviceToken.getValue());
    Serial.print("[MEMORY] Saving Device Token: ");
    Serial.println(deviceToken);
    deviceTokenCanBeSaved = true;
  }

  const char* newLat = portalLatitude.getValue();
  const char* newLon = portalLongitude.getValue();
  if (String(newLat) == "" || String(newLon) == "") {
    Serial.println("[MEMORY] Won't save Location because Latitude or Longitude is empty.");
  } else if (strlen(newLat) >= sizeof(locationLatitudeChar) || strlen(newLon) >= sizeof(locationLongitudeChar)) {
    Serial.println("[MEMORY] Won't save Location because it's too long.");
  } else if (!isNumber(newLat) || !isNumber(newLon)) {
    Serial.println("[MEMORY] Won't save Location because Latitude/Longitude is not a number.");
  } else if (atof(newLat) < -90 || atof(newLat) > 90 || atof(newLon) < -180 || atof(newLon) > 180) {
    Serial.println("[MEMORY] Won't save Location because it's out of range (Latitude -90..90, Longitude -180..180).");
  } else if (String(newLat) == String(locationLatitudeChar) && String(newLon) == String(locationLongitudeChar)) {
    Serial.println("[MEMORY] Won't save Location because it's the same as current value.");
  } else {
    snprintf(locationLatitudeChar, sizeof(locationLatitudeChar), "%s", newLat);
    snprintf(locationLongitudeChar, sizeof(locationLongitudeChar), "%s", newLon);
    locationLatitude = atof(locationLatitudeChar);
    locationLongitude = atof(locationLongitudeChar);
    Serial.print("[MEMORY] Saving Location: ");
    Serial.print(locationLatitudeChar);
    Serial.print(", ");
    Serial.println(locationLongitudeChar);
    weatherAvailable = false; // Force a fresh weather fetch for the new location
    weatherAttempted = false;
    locationCanBeSaved = true;
  }

  portalLatitude.setValue(locationLatitudeChar, sizeof(locationLatitudeChar)); // Show real values (in case user entered them wrong and they were disregarded)
  portalLongitude.setValue(locationLongitudeChar, sizeof(locationLongitudeChar));

  if (deviceIdCanBeSaved || deviceTokenCanBeSaved || locationCanBeSaved) {
    char ok[2+1] = "OK";
    EEPROM.begin(EEPROMsize);
    if (deviceIdCanBeSaved || deviceTokenCanBeSaved) {
      if (deviceIdCanBeSaved) {
        EEPROM.put(EEPROM_attStartAddress, deviceId);
      }
      if (deviceTokenCanBeSaved) {
        EEPROM.put(EEPROM_attStartAddress+sizeof(deviceId), deviceToken);
      }
      EEPROM.put(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken), ok);
    }
    if (locationCanBeSaved) {
      const uint16_t locStart = EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken)+sizeof(ok);
      EEPROM.put(locStart, locationLatitudeChar);
      EEPROM.put(locStart+sizeof(locationLatitudeChar), locationLongitudeChar);
      EEPROM.put(locStart+sizeof(locationLatitudeChar)+sizeof(locationLongitudeChar), ok);
    }
    if (EEPROM.commit()) {
      Serial.println("[MEMORY] Data saved.");
      EEPROM.end();
    } else {
      Serial.println("[MEMORY] Data couldn't be saved to memory.");
      EEPROM.end();
    }
  }
}

bool isNumber(const char* value) {
  if (value[0] != '-' && value[0] != '+' && !isDigit(value[0])) {
    return false;
  }
  if (value[1] != '\0') {
    int i = 1;
    do {
      if (!isDigit(value[i]) && value[i] != '.') {
        return false;
      }
      i++;
    } while(value[i] != '\0');
  }
  return true;
}

void connectAfterSavingData() {
  connectMQTT();
}

void factoryReset() { // Deletes WiFi and AllThingsTalk credentials and reboots Klimerko
  for (int i=0;i<40;i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(50);
    digitalWrite(LED_BUILTIN, LOW);
    delay(50);
  }
  wm.resetSettings();
  ESP.eraseConfig();
  EEPROM.begin(EEPROMsize);
  for (int i=EEPROM_attStartAddress; i <= sizeof(deviceId)+sizeof(deviceToken)+3+sizeof(locationLatitudeChar)+sizeof(locationLongitudeChar)+3; i++) {
    EEPROM.write(i, 0);
  }
  EEPROM.commit();
  EEPROM.end();
  Serial.println("[SYSTEM] Klimerko has been factory reset. All data has been erased. Rebooting in 5 seconds.");
  delay(5000);
  ESP.restart();
}

void wifiConfigWebServerStarted() {
  wm.server->on("/exit", wifiConfigStop); // If user presses Exit, turn off WiFi Configuration Portal.
}

void wifiConfigStarted(WiFiManager *wm) { // Called once WiFi Configuration Portal is started
  wifiConfigActiveSince = millis();
}

void wifiConfigStart() { // Starts WiFi Configuration Portal
  if (!wm.getConfigPortalActive()) {
    Serial.println("[WIFICONFIG] Entering WiFi Configuration Mode...");
    wm.startConfigPortal(klimerkoID, wifiConfigPortalPassword);
    Serial.println("[WIFICONFIG] WiFi Configuration Mode Activated!");
  } else {
    Serial.println("[WIFICONFIG] WiFi Configuration Mode already active!");
  }
  Serial.print("[WIFICONFIG] Use your computer or smartphone to connect to WiFi network '");
  Serial.print(klimerkoID);
  Serial.print("' (password: '");
  Serial.print(wifiConfigPortalPassword);
  Serial.println("') to configure your Klimerko.");
}

void wifiConfigStop() { // Stops WiFi Configuration Portal
  if (wm.getConfigPortalActive()) {
    wm.stopConfigPortal();
    Serial.println("[WIFICONFIG] WiFi Configuration Portal has been stopped.");
  } else {
    Serial.println("[WIFICONFIG] Can't stop WiFi Configuration Portal because it's not running.");
  }
}

void wifiConfigLoop() { // Keep WiFi Configurartion mode portal in the loop if it's supposed to be active
  if (wm.getConfigPortalActive()) {
    wm.process();
     if (millis() - wifiConfigActiveSince >= wifiConfigTimeout * 1000) {
       Serial.println("[WIFICONFIG] WiFi Configuration Mode Expired.");
       wifiConfigStop();
     }
  }
}

void buttonLoop() { // Handles the FLASH button and all it's features
  buttonCurrentState = digitalRead(BUTTON_PIN);
  if (buttonLastState == HIGH && buttonCurrentState == LOW) {
    buttonPressedTime = millis();
    buttonPressed = true;
    buttonLongPressDetected = false;
    // Button is being pressed at the moment
  } else if (buttonLastState == LOW && buttonCurrentState == HIGH) {
    buttonReleasedTime = millis();
    buttonPressed = false;
    long buttonPressDuration = buttonReleasedTime - buttonPressedTime;
    if (buttonPressDuration > buttonShortPressTime && buttonPressDuration < buttonMediumPressTime && buttonPressDuration < buttonLongPressTime) {
      Serial.println("[BUTTON] Short Press Detected!");
      wifiConfigStop();
    } else if (buttonPressDuration > buttonShortPressTime && buttonPressDuration > buttonMediumPressTime && buttonPressDuration < buttonLongPressTime) {
      Serial.println("[BUTTON] Long Press Detected!");
      wifiConfigStart();
    }
  }

  if (buttonPressed && !buttonLongPressDetected) {
    if (millis() - buttonPressedTime > buttonLongPressTime) {
      buttonLongPressDetected = true;
      Serial.println("[BUTTON] Super Long Press Detected!");
      factoryReset();
    }
  }
  buttonLastState = buttonCurrentState;
}

void ledLoop() { // Handles status LED
  if (ledSuccessBlink) {
    for (int i=0;i<6;i++) {
      digitalWrite(LED_BUILTIN, LOW);
      delay(100);
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
    }
    ledSuccessBlink = false;
  }
  
  if (wm.getConfigPortalActive()) {
    ledState = true;
  } else {
    if (wifiConnectionLost || mqttConnectionLost) {
      if (millis() - ledLastUpdate >= ledBlinkInterval) {
        ledState = !ledState;
        ledLastUpdate = millis();
      }
    } else {
      ledState = false;
    }
  }
  
  if (ledState) {
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    digitalWrite(LED_BUILTIN, HIGH);
  }
}

String extractAssetNameFromTopic(String topic) {
  const int devicePrefixLength = 38;
  const int stateSuffixLength = 8;
  return topic.substring(devicePrefixLength, topic.length()-stateSuffixLength);
}

void mqttCallback(char* p_topic, byte* p_payload, unsigned int p_length) {
  Serial.println("[MQTT] Message Received from AllThingsTalk");
  String topic(p_topic);
  
  // Deserialize JSON
  DynamicJsonDocument doc(256);
  char json[256];
  for (int i = 0; i < p_length; i++) {
      json[i] = (char)p_payload[i];
  }
  auto error = deserializeJson(doc, json);
  if (error) {
      Serial.print("[MQTT] Parsing JSON failed. Code: ");
      Serial.println(error.c_str());
      return;
  }

  String asset = extractAssetNameFromTopic(topic);
//  Serial.print("[MQTT] Asset Name: ");
//  Serial.println(asset);

  if (asset == INTERVAL_ASSET) {
    int value = doc["value"];
    changeInterval(value);
  }
}

String wifiSignal() {
  if (!wifiConnectionLost) {
    int signal = WiFi.RSSI();
    String signalString;
    if (signal < -87) {
        signalString = "Horrible";
    } else if (signal >= -87 && signal <= -80) {
        signalString = "Bad";
    } else if (signal > -80 && signal <= -70) {
        signalString = "Decent";
    } else if (signal > -70 && signal <= -55) {
        signalString = "Good";
    } else if (signal > -55) {
        signalString = "Excellent";
    } else {
        signalString = "Error";
    }
    return signalString;
  }
  return "Error";
}

void initPMS() {
  pmsSerial.begin(9600);
  pmsPower(true);
}

void generateID() {
  snprintf(klimerkoID, sizeof(klimerkoID), "%s%i", "KLIMERKO-", ESP.getChipId());
  Serial.print("[ID] Unique Klimerko ID: ");
  Serial.println(klimerkoID);
}

void mqttSubscribeTopics() {
  char command_topic[256];
  snprintf(command_topic, sizeof command_topic, "%s%s%s", "device/", deviceId, "/asset/+/command");
  mqtt.subscribe(command_topic);
}

bool connectMQTT() {
  if (!wifiConnectionLost) {
    Serial.print("[MQTT] Connecting to AllThingsTalk... ");
    if (mqtt.connect(klimerkoID, deviceToken, MQTT_PASSWORD)) {
      Serial.println("Connected!");
      if (mqttConnectionLost) {
        mqttConnectionLost = false;
        ledSuccessBlink = true;
      }
      mqttSubscribeTopics();
      publishDiagnosticData();
      return true;
    } else {
      Serial.print("Failed! Reason: ");
      Serial.println(mqtt.state());
      mqttConnectionLost = true;
      return false;
    }
  }
  return false;
}

void maintainMQTT() {
  mqtt.loop();
  if (mqtt.connected()) {
    if (mqttConnectionLost) {
      mqttConnectionLost = false;
      publishDiagnosticData();
    }
  } else {
    if (!mqttConnectionLost) {
      if (wifiConnectionLost) {
        Serial.println("[MQTT] Lost connection due to WiFi!");
      } else {
        Serial.print("[MQTT] Lost Connection. Reason: ");
        Serial.println(mqtt.state());
      }
      mqttConnectionLost = true;
    }
    if (millis() - mqttReconnectLastAttempt >= mqttReconnectInterval * 1000 && !wifiConnectionLost) {
      connectMQTT();
      mqttReconnectLastAttempt = millis();
    }
  }
}

bool initMQTT() {
  mqtt.setBufferSize(MQTT_MAX_MESSAGE_SIZE);
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setKeepAlive(30);
  mqtt.setCallback(mqttCallback);
  return connectMQTT();
}

bool connectWiFi() {
  Serial.print("[WiFi] Connecting to WiFi... ");
  if(!wm.autoConnect(klimerkoID, wifiConfigPortalPassword)) {
    Serial.print("Failed! Reason: ");
    Serial.println(WiFi.status());
    wifiConnectionLost = true;
    return false;
  } else {
    Serial.print("Connected! IP: ");
    Serial.println(WiFi.localIP());
    wifiConnectionLost = false;
    ledSuccessBlink = true;
    return true;
  }
}

void maintainWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    if (wifiConnectionLost) {
      Serial.print("[WiFi] Connection Re-Established! IP: ");
      Serial.println(WiFi.localIP());
      wifiConnectionLost = false;
      ledSuccessBlink = true;
    }
  } else {
    if (!wifiConnectionLost) {
      Serial.print("[WiFi] Connection Lost! Reason: ");
      Serial.println(WiFi.status());
      wifiConnectionLost = true;
    }
    // AutoReconnect handles this, this here exists as backup
    if (millis() - wifiReconnectLastAttempt >= wifiReconnectInterval * 1000 && !wm.getConfigPortalActive()) {
      connectWiFi();
      wifiReconnectLastAttempt = millis();
    }
  }
}

void initWiFi() {
  wm.setDebugOutput(false);
  wm.addParameter(&portalDeviceID);
  wm.addParameter(&portalDeviceToken);
  wm.addParameter(&portalLatitude);
  wm.addParameter(&portalLongitude);
  wm.addParameter(&portalDisplayFirmwareVersion);
  wm.addParameter(&portalDisplayCredits);
  wm.setSaveParamsCallback(saveData);
  wm.setSaveConfigCallback(connectAfterSavingData);
  wm.setWebServerCallback(wifiConfigWebServerStarted);
  wm.setAPCallback(wifiConfigStarted);
  wm.setConfigPortalBlocking(false);
  wm.setConfigPortalTimeout(wifiConfigTimeout);
  wm.setConnectRetries(2);
  wm.setConnectTimeout(5);
  wm.setDarkMode(true);
  wm.setTitle("Klimerko");
  wm.setHostname(klimerkoID);
  wm.setCountry("RS");
  wm.setEnableConfigPortal(false);
  wm.setParamsPage(false);
  wm.setSaveConnect(true);
  wm.setBreakAfterConfig(true);
  wm.setWiFiAutoReconnect(true);
  WiFi.mode(WIFI_STA);
  Serial.print("[MEMORY] WiFi SSID: ");
  if (wm.getWiFiIsSaved()) {
    Serial.println((String)wm.getWiFiSSID());
  } else {
    Serial.println("Nothing in Memory");
  }
  connectWiFi();
}

void initAvg() {
  pm1.begin();
  pm25.begin();
  pm10.begin();
}

void initPins() {
  pinMode(BUTTON_PIN, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
}

void setup() {
  Serial.begin(115200);
  Serial.println("");
  Serial.println(" ------------------------------ Project 'KLIMERKO' ------------------------------");
  Serial.println("|                  https://github.com/DesconBelgrade/Klimerko                    |");
  Serial.println("|                               www.klimerko.org                                 |");
  Serial.print("|                           Firmware Version: ");
  Serial.print(firmwareVersion);
  Serial.println("                              |");
  Serial.println("|    Hold NodeMCU FLASH button for 2 seconds to enter WiFi Configuration Mode.   |");
  Serial.print("| Sensors are read every ");
  Serial.print(readIntervalSeconds());
  Serial.print(" seconds and averages are published every ");
  Serial.print(dataPublishInterval);
  Serial.println(" minutes. |");
  Serial.println(" --------------------------------------------------------------------------------");
  initAvg();
  initPins();
  initPMS();
  generateID();
  restoreData();
  initWiFi();
  initMQTT();
  Serial.println("");
}

void loop() {
  sensorLoop();
  maintainWiFi();
  maintainMQTT();
  wifiConfigLoop();
  buttonLoop();
  ledLoop();  
}
