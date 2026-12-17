#include <Wire.h>
#include "esp_task_wdt.h"
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_ota_ops.h>
#include "time.h"
#include "esp_task_wdt.h"

//#define TestBoard
const char* timezone = "CET-1CEST,M3.5.0/2,M10.5.0/3";

const char* ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 3600;
const int daylightOffset_sec = 3600;
String networkSsid;
String networkPassword;
String mqttServer;
String mqttUser;
String mqttPassword;
String webPassword;
bool credentialsConfigured = false;
bool readingDOWN = false;
bool readingUP = false;

bool loadNetworkSettings();

#ifndef TestBoard
// --- WiFi & MQTT Configuration ---
const char *mqtt_topic_command = "awning/command";
const char *mqtt_topic_state = "awning/state";
const char *mqtt_topic_alarm = "awning/alarm";
const char *mqtt_topic_info = "awning/info";
const char *mqtt_topic_learn = "awning/learn";
#else
// --- WiFi & MQTT Configuration ---
const char *mqtt_topic_command = "awning1/command";
const char *mqtt_topic_state = "awning1/state";
const char *mqtt_topic_alarm = "awning1/alarm";
const char *mqtt_topic_info = "awning1/info";
const char *mqtt_topic_learn = "awning1/learn";
#endif
const char *mqtt_topic_log = "bot_log";
char TempString[2048];

bool isMovingUp = false;
bool isMovingDown = false;
bool LCDPresent = false;
bool FirstStart = true;
bool ReconnectionSuccess = true;

WiFiClient espClient;
PubSubClient client(espClient);
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Pin configuration
const int PIN_UP = 34;
const int PIN_DOWN = 35;
const int RELAY_POWER = 23;
const int RELAY_DIRECTION = 2;
const int CURRENT_SENSOR_PIN = 32;
const int ANEMO_PIN = 13;
unsigned long currentNormal = 0;
unsigned long currentRun = 0;
unsigned long useCurrent = 0;
int CounterWifiLost = 0;
unsigned long CURRENT_THRESHOLD = 820;
const unsigned long CURRENT_ZERO_DELAY = 500;
volatile unsigned long ActualCurrent;
volatile bool UpdateState = false;
bool movingToTarget = false;

// Additional spinlock for other shared variables
portMUX_TYPE sharedVarMux = portMUX_INITIALIZER_UNLOCKED;
const int GREEN_LED = 27;
const int RED_LED = 26;  // 25
enum LearningState {
  LEARNING_IDLE = 0,
  LEARNING_INIT,
  LEARNING_CURRENT_CONSUPTION,
  LEARNING_WAIT_OPEN_INIT,
  LEARNING_WAIT_CLOSE,
  LEARNING_WAIT_OPEN,
  LEARNING2_INIT,
  REQUEST_RISE_UP_TOTAL_STATUS,
  LEARNING_CLOSE_MANUAL,
  LEARNING_DONE = 255
};
LearningState LearningStateMachine = LEARNING_IDLE;

// Wind sensor parameters
volatile unsigned int tickCount = 256;
volatile unsigned int MAXtickCount = 0;
unsigned long lastWindCheck = 0;
const unsigned long WIND_CHECK_INTERVAL = 3000;
unsigned long WIND_TICK_THRESHOLD = 40;

// Network retry and state management
unsigned long wifiRetryCount = 0;
unsigned long mqttRetryCount = 0;
unsigned long lastWifiRetry = 0;
unsigned long lastMqttRetry = 0;
const unsigned long WIFI_RETRY_BASE_DELAY = 1000;  // Base delay 1 second
const unsigned long MQTT_RETRY_BASE_DELAY = 2000;  // Base delay 2 seconds
const unsigned long MAX_RETRY_DELAY = 30000;       // Max delay 30 seconds
const unsigned long MAX_WIFI_RETRIES = 20;         // Max retries before restart
const unsigned long MAX_MQTT_RETRIES = 10;         // Max MQTT retries before reset

bool AlarmConsuption = false;
bool PrecAlarmConsuption = false;
unsigned long lastConsuptionCheck = 0;
bool wifiConnected = false;
unsigned long lastWifiCheck = 0;
unsigned long lastMQTTCheck = 0;
unsigned long lastwindMQTTCheck = 0;
unsigned long learnTimer = 0;
unsigned long millisStop = 0;
// Debounce
unsigned long lastDebounceTimeUP = 0;
unsigned long lastDebounceTimeDOWN = 0;
const unsigned long DEBOUNCE_DELAY = 50;
bool lastButtonStateUP = HIGH;
bool lastButtonStateDOWN = HIGH;
// --- Preferences ---
Preferences prefs;
// State

unsigned long openDuration = 0;
unsigned long closeDuration = 0;
unsigned long LASTopenDuration = 0;
unsigned long LASTcloseDuration = 0;
unsigned long targetMoveDuration = 0;
unsigned long actualPositionTime = 0;

volatile unsigned long currentMillis = millis();
volatile bool windAlarmActive = false;
volatile unsigned long alarmStartTime = 0;
volatile bool raisingInProgress = false;
unsigned short countergreen = 0;

const unsigned long ALARM_RESET_TIMEOUT = 60000 * 7;  // 7 minutes
const unsigned long ALARM_STOP_UP_TIMEOUT = 60000;

// LED blink
unsigned long lastBlinkTime = 0;
bool ledState = false;
volatile unsigned long lastInterruptTime = 0;

// Learning state machine timers (non-blocking)
unsigned long learningStepStartTime = 0;
unsigned long learningStepDuration = 0;
bool learningStepInProgress = false;

// Auto close configuration
const int AUTO_CLOSE_HOUR = 19;
const int AUTO_CLOSE_MINUTE = 30;

// Safe millis() overflow handling
unsigned long previousMillis = 0;
bool millisOverflowed = false;


// Critical section spinlock for ISR protection
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR windSensorISR() {
  unsigned long currentTime = millis();
  if (currentTime - lastInterruptTime > 10) {  // 10ms debounce
    portENTER_CRITICAL_ISR(&timerMux);
    tickCount++;
    lastInterruptTime = currentTime;
    portEXIT_CRITICAL_ISR(&timerMux);
  }
}

bool first_read_time = true;
bool ntp_configured = false;

void confirmOtaImageIfPending() {
  const esp_partition_t* runningPartition = esp_ota_get_running_partition();
  if (runningPartition == nullptr) {
    Serial.println("Unable to identify running OTA partition");
    return;
  }
  esp_ota_img_states_t imageState;
  esp_err_t result = esp_ota_get_state_partition(runningPartition, &imageState);

  if (result == ESP_OK && imageState == ESP_OTA_IMG_PENDING_VERIFY) {
    result = esp_ota_mark_app_valid_cancel_rollback();
    if (result == ESP_OK) {
      Serial.println("OTA image confirmed; rollback cancelled");
    } else {
      Serial.printf("OTA image confirmation failed: %s\n", esp_err_to_name(result));
    }
  } else if (result != ESP_OK && result != ESP_ERR_NOT_SUPPORTED) {
    Serial.printf("Unable to read OTA image state: %s\n", esp_err_to_name(result));
  }
}

// Safe millis() overflow detection and handling
void checkMillisOverflow() {
  if (currentMillis < previousMillis) {
    millisOverflowed = true;
    Serial.println("millis() overflow detected");
  }
  previousMillis = currentMillis;
}

void CheckLocalTime() {
  static unsigned long lastLocalTimeCheck = 0;
  unsigned long now = millis();
  if (now - lastLocalTimeCheck < 1000) {
    return;
  }
  lastLocalTimeCheck = now;

  // Only check time if WiFi is connected to prevent blocking
  if (!wifiConnected) {
    return;
  }
  
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 20)) {
    Serial.println("Failed to obtain time");
    return;
  } else {
    // Thread-safe access to wind alarm variables
    bool currentWindAlarmActive;
    portENTER_CRITICAL(&sharedVarMux);
    currentWindAlarmActive = windAlarmActive;
    portEXIT_CRITICAL(&sharedVarMux);
    
    if (timeinfo.tm_hour == AUTO_CLOSE_HOUR && timeinfo.tm_min == AUTO_CLOSE_MINUTE && !currentWindAlarmActive) {
      portENTER_CRITICAL(&sharedVarMux);
      windAlarmActive = true;
      alarmStartTime = currentMillis;
      portEXIT_CRITICAL(&sharedVarMux);
      
      retractAwningDueToAlarm();
      sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Auto close awning for the end of the day %02d:%02d\"}", AUTO_CLOSE_HOUR, AUTO_CLOSE_MINUTE);
      if (client.connected()) client.publish(mqtt_topic_log, TempString);
    }
  }
  //Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
}

bool devicePresent(byte address) {
  Wire.begin(21, 22);     // SDA, SCL
  Wire.setClock(100000);  // Imposta frequenza a 100 kHz
  // Removed blocking delay - I2C initialization is immediate
  Serial.println("Scansione I2C...");
  Wire.beginTransmission(address);
  return (Wire.endTransmission() == 0);
}

int rssi_to_percentage(int rssi) {
  const int RSSI_MIN = -100;
  const int RSSI_MAX = -30;

  if (rssi < RSSI_MIN) {
    rssi = RSSI_MIN;
  } else if (rssi > RSSI_MAX) {
    rssi = RSSI_MAX;
  }

  int percentage = ((rssi - RSSI_MIN) * 100) / (RSSI_MAX - RSSI_MIN);
  return percentage;
}

void setup_wifi() {
#ifndef TestBoard
  WiFi.hostname("Esp32Awning1");
#else
  WiFi.hostname("Esp32AwningTest");
#endif
  if (!credentialsConfigured) {
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP("Awning-Setup", "TendaSetup2026")) {
      Serial.println("Impossibile avviare l'access point di configurazione");
      return;
    }
    Serial.print("Configurazione iniziale disponibile su http://");
    Serial.println(WiFi.softAPIP());
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(networkSsid.c_str(), networkPassword.c_str());
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  Serial.println("Connecting to WiFi...");
  // Reset retry counters on new connection attempt
  wifiRetryCount = 0;
  lastWifiRetry = millis();
}

// Validate and sanitize MQTT input
bool validateMqttInput(const String& msg, float& value) {
  if (msg.length() == 0 || msg.length() > 20) return false;
  
  // Check for valid numeric characters only
  for (int i = 0; i < msg.length(); i++) {
    if (!isDigit(msg[i]) && msg[i] != '.' && msg[i] != '-') {
      return false;
    }
  }
  
  value = msg.toFloat();
  return (value >= 0 && value <= 120); // Valid percentage range
}

void callback(char *topic, byte *message, unsigned int length) {
  // Input validation
  if (length == 0 || length > 50) {
    Serial.println("Invalid MQTT message length");
    return;
  }
  
  String msg;
  for (int i = 0; i < length; i++)
    msg += (char)message[i];
  msg.trim();

  if (msg == "learn") {
    prefs.begin("awn", false);
    prefs.putULong("useCurrent", 1);
    useCurrent = 1;
    prefs.end();
    startLearning();
  }if (msg == "learn2") {
    startLearning2();
  } else if (msg == "endday") {
    windAlarmActive = true;
    alarmStartTime = currentMillis;
    retractAwningDueToAlarm();
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Close awning for the end of the day from BOT\"}");
    client.publish(mqtt_topic_log, TempString);
  } else if (msg == "reboot") {
    ESP.restart();
  } else if (msg == "state") {
    UpdateState = true;
  } else if (msg == "current") {
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"ActualCurrent: %u\" }", ActualCurrent);
    client.publish(mqtt_topic_log, TempString);
    sprintf(TempString, "{\"ActualCurrent\": %u }", ActualCurrent);
    client.publish(mqtt_topic_info, TempString);
  } else if (msg == "wind") {
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Wind: %u\" }", tickCount);
    client.publish(mqtt_topic_log, TempString);
    sprintf(TempString, "{\"Wind\": %u }", tickCount);
    client.publish(mqtt_topic_info, TempString);
  } else if (msg == "info") {
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Request info: openDuration: %u, closeDuration: %u, actualPositionTime: %u, targetMoveDuration: %u, WIND_TICK_THRESHOLD: %u, currentNormal: %u, currentRun: %u, CURRENT_THRESHOLD: %u, WiFi_signal : %u, useCurrent : %u\"}", openDuration, closeDuration, actualPositionTime, targetMoveDuration, WIND_TICK_THRESHOLD, currentNormal, currentRun, CURRENT_THRESHOLD, rssi_to_percentage(WiFi.RSSI()), useCurrent);
    client.publish(mqtt_topic_log, TempString);
    sprintf(TempString, "{\"openDuration\": %u , \"closeDuration\": %u , \"actualPositionTime\": %u , \"targetMoveDuration\": %u, \"WIND_TICK_THRESHOLD\": %u, \"currentNormal\": %u, \"currentRun\": %u, \"CURRENT_THRESHOLD\": %u, \"WiFi_signal\" : %u}", openDuration, closeDuration, actualPositionTime, targetMoveDuration, WIND_TICK_THRESHOLD, currentNormal, currentRun, CURRENT_THRESHOLD, rssi_to_percentage(WiFi.RSSI()));
    client.publish(mqtt_topic_info, TempString);
  } else if (msg.startsWith("set ")) {
    float percent;
    String percentStr = msg.substring(4);
    if (validateMqttInput(percentStr, percent)) {
      moveToPercentage(percent);
    } else {
      Serial.println("Invalid percentage value");
      sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Invalid percentage: %s\"}", percentStr.c_str());
      client.publish(mqtt_topic_log, TempString);
    }
  } else if (msg.startsWith("setDuration ")) {
    int duration = msg.substring(12).toInt();
    if (duration >= 5000 && duration <= 120000) { // 5s to 2min range
      closeDuration = duration;
      openDuration = duration;
      prefs.begin("awn", false);
      prefs.putULong("openTime", openDuration);
      prefs.putULong("closeTime", closeDuration);
      prefs.putULong("useCurrent", 0);
      useCurrent = 0;
      prefs.end();
      sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Duration set to %d ms\"}", duration);
      client.publish(mqtt_topic_log, TempString);
    } else {
      Serial.println("Invalid duration value");
    }
  } else if (msg.startsWith("setTick ")) {
    int tickThreshold = msg.substring(8).toInt();
    if (tickThreshold >= 10 && tickThreshold <= 200) { // Reasonable range
      WIND_TICK_THRESHOLD = tickThreshold;
      prefs.begin("awn", false);
      prefs.putULong("tickThreshold", WIND_TICK_THRESHOLD);
      prefs.end();
      sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"setTick %d\"}", tickThreshold);
      client.publish(mqtt_topic_log, TempString);
    } else {
      Serial.println("Invalid tick threshold value");
    }
  }
}

// Calculate exponential backoff delay
unsigned long calculateBackoffDelay(unsigned long retryCount, unsigned long baseDelay) {
  unsigned long delay = baseDelay * (1UL << min(retryCount, 5UL)); // Cap at 2^5 = 32x
  return min(delay, MAX_RETRY_DELAY);
}

bool attemptMqttConnection() {
  client.setServer(mqttServer.c_str(), 1883);
  client.setBufferSize(2048);
  client.setCallback(callback);
  
#ifndef TestBoard
  String clientId = "ESP32_Awning_" + String(random(0xffff), HEX);
  bool connected = mqttUser.length() == 0 && mqttPassword.length() == 0
                       ? client.connect(clientId.c_str())
                       : client.connect(clientId.c_str(), mqttUser.c_str(), mqttPassword.c_str());
#else
  String clientId = "ESP32_AwningTest_" + String(random(0xffff), HEX);
  bool connected = mqttUser.length() == 0 && mqttPassword.length() == 0
                       ? client.connect(clientId.c_str())
                       : client.connect(clientId.c_str(), mqttUser.c_str(), mqttPassword.c_str());
#endif

  if (connected) {
    client.subscribe(mqtt_topic_command);
    Serial.println("MQTT connected and subscribed to topic.");
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"MQTT_CONNECTED\"}");
    client.publish(mqtt_topic_log, TempString);
    mqttRetryCount = 0; // Reset retry counter on success
    return true;
  } else {
    Serial.print("MQTT connection failed. Code: ");
    Serial.print(client.state());
    Serial.print(", Retry: ");
    Serial.println(mqttRetryCount);
    return false;
  }
}

void reconnect() {
  if (!client.connected() && wifiConnected) {
    unsigned long now = millis();
    
    // Check if enough time has passed for retry
    unsigned long retryDelay = calculateBackoffDelay(mqttRetryCount, MQTT_RETRY_BASE_DELAY);
    if (now - lastMqttRetry >= retryDelay) {
      lastMqttRetry = now;
      
      if (mqttRetryCount >= MAX_MQTT_RETRIES) {
        Serial.println("Max MQTT retries reached, resetting MQTT client");
        client.disconnect();
        mqttRetryCount = 0;
        return;
      }
      
      if (attemptMqttConnection()) {
        return; // Success
      }
      
      mqttRetryCount++;
    }
  }
}

int readCurrent() {
  int raw = analogRead(CURRENT_SENSOR_PIN);
/*  if (LCDPresent) {
    lcd.setCursor(0, 3);
    lcd.print("                ");
    lcd.setCursor(0, 3);
    lcd.print(raw);
  }*/
  return raw;
}

bool isCurrentZero() {
  static unsigned long belowThresholdStart = 0;
  int current = readCurrent();

  if (useCurrent == 0) {
    return false;
  }

  if (current < CURRENT_THRESHOLD) {
    if (belowThresholdStart == 0)
      belowThresholdStart = millis();
    else if (millis() - belowThresholdStart >= CURRENT_ZERO_DELAY)
      return true;
  } else {
    belowThresholdStart = 0;
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  Serial.println("BOOT OK");
  // Inizializza watchdog software a 30 secondi  // Configurazione watchdog software a 30 secondi
  esp_task_wdt_config_t twdt_config = {
      .timeout_ms = 30000,   // timeout in millisecondi
      .idle_core_mask = (1 << portNUM_PROCESSORS) - 1, // tutte le CPU
      .trigger_panic = true  // resetta su timeout
  };

  esp_task_wdt_init(&twdt_config);
  esp_task_wdt_add(NULL);      // Aggiungi il task corrente (loop)

#ifdef TestBoard
  Serial.println("TestBoard mode enabled");
  // Removed blocking delay - system will work immediately
#endif
  pinMode(CURRENT_SENSOR_PIN, INPUT);
  pinMode(PIN_UP, INPUT_PULLUP);
  pinMode(PIN_DOWN, INPUT_PULLUP);
  pinMode(RELAY_POWER, OUTPUT);
  pinMode(RELAY_DIRECTION, OUTPUT);
  pinMode(ANEMO_PIN, INPUT_PULLUP);

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(ANEMO_PIN), windSensorISR, FALLING);

  digitalWrite(RELAY_POWER, LOW);
  digitalWrite(RELAY_DIRECTION, LOW);
  if (devicePresent(0x27)) {
    LCDPresent = true;
  }
  Serial.print("LCD ");
  Serial.println(LCDPresent);
  Serial.println("");
  credentialsConfigured = loadNetworkSettings();
  setup_wifi();
  otaWebBegin();
  prefs.begin("awn", true);
  if (credentialsConfigured) client.setServer(mqttServer.c_str(), 1883);
  client.setBufferSize(2048);
  client.setCallback(callback);

  currentNormal = prefs.getULong("currentNormal", 730);
  currentRun = prefs.getULong("currentRun", 850);
  CURRENT_THRESHOLD = prefs.getULong("CURRENT_THRESHOLD", 820);
  openDuration = prefs.getULong("openTime", 10);
  useCurrent = prefs.getULong("useCurrent", 0);
  closeDuration = prefs.getULong("closeTime", 10);
  WIND_TICK_THRESHOLD = prefs.getULong("tickThreshold", 40);

  prefs.end();

  Serial.println("Awning controller ready");

  if (LCDPresent) {
    lcd.init();
    lcd.backlight();
    lcd.setCursor(0, 0);
    lcd.print("Sistema pronto");
    // Remove blocking delay - LCD will display immediately
    lcd.clear();
  }
   
  // NTP configuration will be done after WiFi connection in loop()
  // configTzTime(timezone, ntpServer);  // MOVED TO AFTER WIFI CONNECTION
  // CheckLocalTime();                   // MOVED TO AFTER WIFI CONNECTION
  confirmOtaImageIfPending();
}

void loop() {
  esp_task_wdt_reset();
  otaWebHandleClient();
  currentMillis = millis();
  checkMillisOverflow();
  
  // Thread-safe access to ActualCurrent
  portENTER_CRITICAL(&sharedVarMux);
  ActualCurrent = readCurrent();
  portEXIT_CRITICAL(&sharedVarMux);
  
  CheckLocalTime();
  if (currentRun > currentNormal && ActualCurrent > (currentRun + (currentRun - currentNormal))) {
    AlarmConsuption = true;
  }

  if (WiFi.status() != WL_CONNECTED) {
    if (wifiConnected) {
      Serial.println("WiFi lost, reconnecting...");
      wifiConnected = false;
    }
  }
  
  if (currentMillis - lastConsuptionCheck >= 500) {
    lastConsuptionCheck = currentMillis;

    if (AlarmConsuption && PrecAlarmConsuption && useCurrent == 1) {
      if (wifiConnected && client.connected())
      {
        sprintf(TempString, "{\"wind\": %u , \"state\": \"ABNORMAL CONSUPTION %ld\"}", tickCount, ActualCurrent);
        client.publish(mqtt_topic_alarm, TempString);
        sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"ABNORMAL CONSUPTION %ld\"}", ActualCurrent);
        client.publish(mqtt_topic_log, TempString);
      }
    }
    if (AlarmConsuption) {
      PrecAlarmConsuption = true;
      AlarmConsuption = false;
    } else {
      PrecAlarmConsuption = false;
    }
  }

  // --- Enhanced WiFi management with exponential backoff ---
  if (credentialsConfigured && currentMillis - lastWifiCheck >= 30000) {
    lastWifiCheck = currentMillis;

    if (WiFi.status() != WL_CONNECTED) {
      if (wifiConnected) {
        Serial.println("WiFi lost, starting reconnection process...");
        wifiConnected = false;
        lastWifiRetry = currentMillis;
        wifiRetryCount = 0;
      } else {
        // Use exponential backoff for WiFi retries
        unsigned long retryDelay = calculateBackoffDelay(wifiRetryCount, WIFI_RETRY_BASE_DELAY);
        if (currentMillis - lastWifiRetry >= retryDelay) {
          Serial.print("WiFi retry attempt: ");
          Serial.print(wifiRetryCount + 1);
          Serial.print(", delay was: ");
          Serial.println(retryDelay);
          
          WiFi.disconnect();
          // Removed blocking delay - WiFi operations are asynchronous
          WiFi.reconnect();
          
          lastWifiRetry = currentMillis;
          wifiRetryCount++;
          
          if (wifiRetryCount >= MAX_WIFI_RETRIES) {
            Serial.println("Max WiFi retries reached, restarting ESP32...");
            sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"ESP32 restart due to WiFi failure\"}");
            if (client.connected()) client.publish(mqtt_topic_log, TempString);
            // Small delay to ensure message is sent before restart
            unsigned long restartTime = millis();
            while (millis() - restartTime < 1000 && client.connected()) {
              client.loop();
              esp_task_wdt_reset();
            }
            ESP.restart();
          }
        }
      }
    } else {
      if (!wifiConnected) {
        Serial.println("WiFi reconnected successfully");
        wifiConnected = true;
        wifiRetryCount = 0;
        // Reset MQTT retry counter as well since WiFi is back
        mqttRetryCount = 0;
        Serial.print("OTA URL: http://");
        Serial.println(WiFi.localIP());
        
        // Configure NTP now that WiFi is connected
        if (!ntp_configured) {
          configTzTime(timezone, ntpServer);
          ntp_configured = true;
          Serial.println("NTP configured after WiFi connection");
        }
        
        sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"WiFi reconnected after %u retries\"}", wifiRetryCount);
        if (client.connected()) client.publish(mqtt_topic_log, TempString);
      }
    }
  }

  if (currentMillis - lastwindMQTTCheck >= 600000 || UpdateState) {
    UpdateState = false;
    if (wifiConnected && client.connected()) {
      lastwindMQTTCheck = currentMillis;
	  /*do not change this message! "{\"wind\": %u , \"WiFi_signal\" : %u, \"position\" : %u}"*/
      sprintf(TempString, "{\"wind\": %u , \"WiFi_signal\" : %u, \"position\" : %u}", MAXtickCount, rssi_to_percentage(WiFi.RSSI()),(unsigned int)((float)((float)actualPositionTime/(float)openDuration) * 100));
      client.publish(mqtt_topic_state, TempString);
      sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"wind: %u , WiFi_signal : %u, position : %u\"}", MAXtickCount, rssi_to_percentage(WiFi.RSSI()),(unsigned int)((float)((float)actualPositionTime/(float)openDuration) * 100));
      client.publish(mqtt_topic_log, TempString);
      MAXtickCount = 0;
    }
  }

  if (wifiConnected) {
    // Check MQTT connection more frequently but attempt reconnection with backoff
    if (currentMillis - lastMQTTCheck >= 5000) {
      lastMQTTCheck = currentMillis;
      if (!client.connected()) {
        reconnect(); // Now uses exponential backoff internally
      } else {
        // Reset retry counter on successful connection
        if (mqttRetryCount > 0) {
          mqttRetryCount = 0;
          ReconnectionSuccess = true;
        }
      }
    }
    
    if (client.connected()) {
      client.loop();
    } else {
      // Only log occasionally to avoid spam
      static unsigned long lastLogTime = 0;
      if (currentMillis - lastLogTime >= 30000) {
        Serial.println("MQTT client not connected");
        lastLogTime = currentMillis;
      }
    }
  }

  if (currentMillis - lastWindCheck >= WIND_CHECK_INTERVAL) {
    lastWindCheck = currentMillis;

    unsigned int currentTickCount;
    portENTER_CRITICAL(&timerMux);
    currentTickCount = tickCount;
    tickCount = 0;
    portEXIT_CRITICAL(&timerMux);

    Serial.print("Wind tick/s: ");
    Serial.println(currentTickCount);
    if (LCDPresent) {
      lcd.setCursor(0, 0);
      lcd.print("Wind tick:      ");
      lcd.setCursor(11, 0);
      lcd.print(currentTickCount);
    }

    if (currentTickCount >= WIND_TICK_THRESHOLD && !windAlarmActive) {
      windAlarmActive = true;
      alarmStartTime = currentMillis;
      retractAwningDueToAlarm();
      if (wifiConnected && client.connected()) {
        sprintf(TempString, "{\"wind\": %u , \"state\": \"WIND ALARM\"}", currentTickCount);
        client.publish(mqtt_topic_alarm, TempString);
        sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"WIND ALARM %u\"}", currentTickCount);
        client.publish(mqtt_topic_log, TempString);
      }
    }
    if (MAXtickCount < currentTickCount && currentTickCount < 200) {
      MAXtickCount = currentTickCount;
    }
  }

  if (windAlarmActive && LearningStateMachine != LEARNING_IDLE) {
    LearningStateMachine = LEARNING_IDLE;
    learningStepInProgress = false;
    stopAwning();
  }

  if (LearningStateMachine != LEARNING_IDLE) {
    switch (LearningStateMachine) {
      case LEARNING_INIT:
        LASTopenDuration = openDuration;
        LASTcloseDuration = closeDuration;
        learnTimer = currentMillis;
        LearningStateMachine = LEARNING_CURRENT_CONSUPTION;
        client.publish(mqtt_topic_learn, "LEARNING_CURRENT_CONSUPTION");
        sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_CURRENT_CONSUPTION\"}");
        client.publish(mqtt_topic_log, TempString);
        break;
      case LEARNING_CURRENT_CONSUPTION:
        if (!learningStepInProgress) {
          // Initialize non-blocking learning sequence
          learningStepInProgress = true;
          learningStepStartTime = currentMillis;
          learningStepDuration = 0; // Start immediately
          stopAwning();
        }
        
        // Non-blocking state machine for current consumption learning
        if (currentMillis - learningStepStartTime >= learningStepDuration) {
          static int learningSubStep = 0;
          
          switch (learningSubStep) {
            case 0: // Stop and prepare
              stopAwning();
              learningStepDuration = 1000;
              learningSubStep++;
              break;
            case 1: // Lower for 7 seconds
              lowerAwning();
              learningStepDuration = 7000;
              learningSubStep++;
              break;
            case 2: // Stop
              stopAwning();
              learningStepDuration = 2000;
              learningSubStep++;
              break;
            case 3: // Raise for 2 seconds
              raiseAwning();
              learningStepDuration = 2000;
              learningSubStep++;
              break;
            case 4: // Read current run and stop
              currentRun = readCurrent();
              stopAwning();
              learningStepDuration = 1000;
              learningSubStep++;
              break;
            case 5: // Read normal current and conclude
              currentNormal = readCurrent();
              if (currentRun > currentNormal) {
                CURRENT_THRESHOLD = currentNormal + ((currentRun - currentNormal) / 2);
              } else {
                CURRENT_THRESHOLD = 0;
                useCurrent = 0;
                prefs.begin("awn", false);
                prefs.putULong("useCurrent", 0);
                prefs.end();
              }
              LearningStateMachine = LEARNING_WAIT_OPEN_INIT;
              client.publish(mqtt_topic_learn, "LEARNING_WAIT_OPEN_INIT");
              sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_WAIT_OPEN_INIT\"}");
              client.publish(mqtt_topic_log, TempString);
              raiseAwning();
              learningStepInProgress = false;
              learningSubStep = 0;
              break;
          }
          learningStepStartTime = currentMillis;
        }
        break;
      case LEARNING_WAIT_OPEN_INIT:
        if (isCurrentZero() || currentMillis - learnTimer >= 60000) {
          stopAwning();
          // Small delay before next step (non-blocking timer)
          if (currentMillis - learningStepStartTime >= 1000) {
            learnTimer = currentMillis;
            openDuration = currentMillis;
            LearningStateMachine = LEARNING_WAIT_CLOSE;
            client.publish(mqtt_topic_learn, "LEARNING_WAIT_CLOSE");
            sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_WAIT_CLOSE\"}");
            client.publish(mqtt_topic_log, TempString);
            lowerAwning();
          }
        } else {
          raiseAwning();
        }
        break;
      case LEARNING_WAIT_CLOSE:
        if (isCurrentZero() || currentMillis - learnTimer >= 90000) {
          if (currentMillis - learnTimer >= 90000) {
            prefs.begin("awn", false);
            prefs.putULong("useCurrent", 0);
            useCurrent = 0;
            prefs.end();
            LearningStateMachine = LEARNING_DONE;
            client.publish(mqtt_topic_learn, "LEARNING_ERROR");
            openDuration = LASTopenDuration;
            closeDuration = LASTcloseDuration;
            sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_ERROR\"}");
            client.publish(mqtt_topic_log, TempString);
            actualPositionTime = 0;
          } else {
            openDuration = currentMillis - openDuration;
            stopAwning();
            // Small delay before next step (non-blocking timer)
            static unsigned long closeStopTime = 0;
            if (closeStopTime == 0) {
              closeStopTime = currentMillis;
            }
            if (currentMillis - closeStopTime >= 1000) {
              learnTimer = currentMillis;
              closeDuration = currentMillis;
              LearningStateMachine = LEARNING_WAIT_OPEN;
              client.publish(mqtt_topic_learn, "LEARNING_WAIT_OPEN");
              sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_WAIT_OPEN\"}");
              client.publish(mqtt_topic_log, TempString);
              raiseAwning();
              closeStopTime = 0; // Reset for next use
            }
          }
        } else {
          lowerAwning();
        }
        break;
      case LEARNING_WAIT_OPEN:
        if (isCurrentZero() || currentMillis - learnTimer >= 90000) {
          if (currentMillis - learnTimer >= 90000) {
            prefs.begin("awn", false);
            prefs.putULong("useCurrent", 0);
            useCurrent = 0;
            prefs.end();
            LearningStateMachine = LEARNING_DONE;
            client.publish(mqtt_topic_learn, "LEARNING_ERROR");
            openDuration = LASTopenDuration;
            closeDuration = LASTcloseDuration;
            sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_ERROR\"}");
            client.publish(mqtt_topic_log, TempString);
            actualPositionTime = 0;
          } else {
            closeDuration = currentMillis - closeDuration;
            stopAwning();
            // Small delay before conclusion (non-blocking timer)
            static unsigned long openStopTime = 0;
            if (openStopTime == 0) {
              openStopTime = currentMillis;
            }
            if (currentMillis - openStopTime >= 1000) {
              learnTimer = currentMillis;
              LearningStateMachine = LEARNING_DONE;
              client.publish(mqtt_topic_learn, "LEARNING_DONE");
              sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_DONE\"}");
              client.publish(mqtt_topic_log, TempString);
              actualPositionTime = 0;
              prefs.begin("awn", false);
              prefs.putULong("openTime", openDuration);
              prefs.putULong("closeTime", closeDuration);
              prefs.putULong("CURRENT_THRESHOLD", CURRENT_THRESHOLD);
              prefs.putULong("currentNormal", currentNormal);
              prefs.putULong("currentRun", currentRun);
              prefs.end();
              openStopTime = 0; // Reset for next use
            }
          }
        } else {
          raiseAwning();
        }
        break;
      //manual learn  
      case LEARNING2_INIT:
        LASTopenDuration = openDuration;
        LASTcloseDuration = closeDuration;
        learnTimer = currentMillis;
        LearningStateMachine = REQUEST_RISE_UP_TOTAL_STATUS;
        client.publish(mqtt_topic_learn, "REQUEST_RISE_UP_TOTAL_STATUS");
        sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: REQUEST_RISE_UP_TOTAL_STATUS\"}");
        client.publish(mqtt_topic_log, TempString);
        break;
      case REQUEST_RISE_UP_TOTAL_STATUS:
          // --- Button debounce logic ---
        readingUP = digitalRead(PIN_UP);
        if (readingUP != lastButtonStateUP) {
          lastDebounceTimeUP = currentMillis;
        }
        if ((currentMillis - lastDebounceTimeUP) > DEBOUNCE_DELAY) {
          if (readingUP == LOW && !windAlarmActive) {
            movingToTarget = false;
            raiseAwning();
          }
        }
        lastButtonStateUP = readingUP;

        readingDOWN = digitalRead(PIN_DOWN);
        if (readingDOWN != lastButtonStateDOWN) {
          lastDebounceTimeDOWN = currentMillis;
        }
        if ((currentMillis - lastDebounceTimeDOWN) > DEBOUNCE_DELAY) {
          if (readingDOWN == LOW && !windAlarmActive) {
            movingToTarget = false;
            lowerAwning();
          }
        }
        lastButtonStateDOWN = readingDOWN;
        if(lastButtonStateDOWN)
        {  
            closeDuration = currentMillis;
            LearningStateMachine = LEARNING_CLOSE_MANUAL;
            client.publish(mqtt_topic_learn, "LEARNING_CLOSE_MANUAL");
            sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_CLOSE_MANUAL\"}");
            client.publish(mqtt_topic_log, TempString);
        }
        if (readingUP == HIGH && readingDOWN == HIGH && !raisingInProgress && !movingToTarget) {
          stopAwning();
        }
        break;
      case LEARNING_CLOSE_MANUAL:
        readingDOWN = digitalRead(PIN_DOWN);
        if (readingDOWN != lastButtonStateDOWN) {
          lastDebounceTimeDOWN = currentMillis;
        }
        if ((currentMillis - lastDebounceTimeDOWN) > DEBOUNCE_DELAY) {
          if (readingDOWN == LOW && !windAlarmActive) {
            movingToTarget = false;
            lowerAwning();
          }
        }
        lastButtonStateDOWN = readingDOWN;
        if(!lastButtonStateDOWN)
        {  
            stopAwning();
            closeDuration = currentMillis - closeDuration;
            openDuration = closeDuration;
            CURRENT_THRESHOLD = 0;
            currentNormal = 0;
            currentRun = 0;
            LearningStateMachine = LEARNING_DONE;
            client.publish(mqtt_topic_learn, "LEARNING_DONE");
            sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"Learn status: LEARNING_DONE\"}");
            client.publish(mqtt_topic_log, TempString);
            actualPositionTime = openDuration;
            prefs.begin("awn", false);
            prefs.putULong("openTime", openDuration);
            prefs.putULong("closeTime", closeDuration);
            prefs.putULong("CURRENT_THRESHOLD", CURRENT_THRESHOLD);
            prefs.putULong("currentNormal", currentNormal);
            prefs.putULong("currentRun", currentRun);
            prefs.end();
        }
        break;
      default:
        LearningStateMachine = LEARNING_IDLE;
        break;
    }
    return;
  }

  // --- LED blinking ---
  if (windAlarmActive) {
    if (currentMillis - lastBlinkTime >= 100) {
      ledState = !ledState;
      digitalWrite(RED_LED, ledState);
      if (raisingInProgress) {
        digitalWrite(GREEN_LED, LOW);
      } else {
        digitalWrite(GREEN_LED, ledState);
      }
      lastBlinkTime = currentMillis;
    }
  } else {
    if (currentMillis - lastBlinkTime >= 100) {
      countergreen++;
      ledState = countergreen % 50 == 0;
      digitalWrite(GREEN_LED, ledState);
      digitalWrite(RED_LED, LOW);
      lastBlinkTime = currentMillis;
    }
  }

  if(FirstStart && wifiConnected && client.connected())
  {
    FirstStart = false;
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"START BOARD\"}");
    client.publish(mqtt_topic_log, TempString);
  }

  if(ReconnectionSuccess && wifiConnected && client.connected())
  {
    ReconnectionSuccess = false;
    sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"ReconnectionSuccess\"}");
    client.publish(mqtt_topic_log, TempString);
  }

  // --- Wind alarm reset ---
  if (windAlarmActive) {
    if (LCDPresent) {
      lcd.setCursor(0, 1);
      lcd.print("Allarme!       ");
      lcd.setCursor(9, 1);
      lcd.print((ALARM_RESET_TIMEOUT / 1000) - ((unsigned long)((currentMillis - alarmStartTime) / 1000)));
    }
    actualPositionTime = 0;
    if (currentMillis - alarmStartTime >= ALARM_RESET_TIMEOUT) {
      Serial.println("Wind alarm reset.");
      if (LCDPresent) {
        lcd.setCursor(0, 1);
        lcd.print("Allarm reset   ");
      }
      raisingInProgress = false;
      windAlarmActive = false;
    } else {
      if (currentMillis - alarmStartTime >= ALARM_STOP_UP_TIMEOUT) {
        //Serial.println("Wind alarm stop UP.");
        raisingInProgress = false;
      } else {
        raiseAwning();
      }
    }
  }

  if (movingToTarget && !windAlarmActive) {
    if (isMovingDown) {
      if (actualPositionTime < targetMoveDuration) {
        lowerAwning();
      } else {
        stopAwning();
        movingToTarget = false;
        isMovingDown = false;
      }
    } else if (isMovingUp) {
      if (actualPositionTime > targetMoveDuration) {
        raiseAwning();
      } else {
        stopAwning();
        movingToTarget = false;
        isMovingUp = false;
      }
    }
  }

  // --- Button debounce logic ---
  readingUP = digitalRead(PIN_UP);
  if (readingUP != lastButtonStateUP) {
    lastDebounceTimeUP = currentMillis;
  }
  if ((currentMillis - lastDebounceTimeUP) > DEBOUNCE_DELAY) {
    if (readingUP == LOW && !windAlarmActive) {
      movingToTarget = false;
      raiseAwning();
    }
  }
  lastButtonStateUP = readingUP;

  readingDOWN = digitalRead(PIN_DOWN);
  if (readingDOWN != lastButtonStateDOWN) {
    lastDebounceTimeDOWN = currentMillis;
  }
  if ((currentMillis - lastDebounceTimeDOWN) > DEBOUNCE_DELAY) {
    if (readingDOWN == LOW && !windAlarmActive) {
      movingToTarget = false;
      lowerAwning();
    }
  }
  lastButtonStateDOWN = readingDOWN;

  // Stop motor if no button pressed and no automatic raise
  if (readingUP == HIGH && readingDOWN == HIGH && !raisingInProgress && !movingToTarget) {
    stopAwning();
  }
}

// --- Relay logic updated to support double-deviator wiring ---

void raiseAwning() {
  Serial.println("UP.");
  if (raisingInProgress == false) {
    if (LCDPresent) {
      lcd.setCursor(0, 1);
      lcd.print("UP...       ");
    }
  }
  if (digitalRead(RELAY_POWER) == HIGH && digitalRead(RELAY_DIRECTION) != LOW) {
    digitalWrite(RELAY_POWER, LOW);
    delay(50);
  }
  digitalWrite(RELAY_DIRECTION, LOW);  // Direction: UP
  delay(50);
  digitalWrite(RELAY_POWER, HIGH);     // Power ON
  
  if (isCurrentZero() == false) {
    // Safe position calculation with overflow protection
    unsigned long deltaTime = millis() - millisStop;
    if (deltaTime < 1000000) { // Sanity check: less than ~16 minutes
      if (actualPositionTime >= deltaTime) {
        actualPositionTime -= deltaTime;
      } else {
        actualPositionTime = 0; // Prevent underflow
      }
    }
  }
  millisStop = millis();
}

void lowerAwning() {
  Serial.println("DOWN.");
  if (LCDPresent) {
    lcd.setCursor(0, 1);
    lcd.print("DOWN...      ");
  }
  if (digitalRead(RELAY_POWER) == HIGH && digitalRead(RELAY_DIRECTION) != HIGH) {
    digitalWrite(RELAY_POWER, LOW);
    delay(50);
  }
  digitalWrite(RELAY_DIRECTION, HIGH);  // Direction: DOWN
  delay(50);
  digitalWrite(RELAY_POWER, HIGH);  // Power ON
  
  if (isCurrentZero() == false) {
    // Safe position calculation with overflow protection
    unsigned long deltaTime = millis() - millisStop;
    if (deltaTime < 1000000) { // Sanity check: less than ~16 minutes
      actualPositionTime += deltaTime;
      if (actualPositionTime > openDuration) {
        actualPositionTime = openDuration;
      }
    }
  }
  millisStop = millis();
}

void stopAwning() {
  millisStop = millis();
  digitalWrite(RELAY_POWER, LOW);
  // Remove blocking delay - system responds fast enough
  digitalWrite(RELAY_DIRECTION, LOW);
  isMovingUp = false;
  isMovingDown = false;
  movingToTarget = false;
  if (!windAlarmActive) {
    if (LCDPresent) {
      lcd.setCursor(0, 1);
      lcd.print("Fermo           ");
    }
  }
}

void retractAwningDueToAlarm() {
  Serial.println("Wind alarm! Retracting awning...");
  targetMoveDuration = 0;
  movingToTarget = false;
  raisingInProgress = true;
}

void startLearning() {
  if (windAlarmActive) return;
  LearningStateMachine = LEARNING_INIT;
}
void startLearning2() {
  if (windAlarmActive) return;
  LearningStateMachine = LEARNING2_INIT;
}

void moveToPercentage(float percent) {
  if (percent < 0 || percent > 100 || openDuration == 0 || closeDuration == 0)
    return;

  if (percent == 100) {
    percent = 120;
  }

  targetMoveDuration = (unsigned long)((float)openDuration * (percent * 0.01));

  if (targetMoveDuration > actualPositionTime) {
    isMovingDown = true;
    isMovingUp = false;
  } else if (targetMoveDuration < actualPositionTime) {
    isMovingUp = true;
    isMovingDown = false;
  } else {
    isMovingUp = false;
    isMovingDown = false;
    return;  // already at position
  }
  Serial.println("moveToPercentage");
  Serial.println(targetMoveDuration);

  sprintf(TempString, "{\"sender\": \"Awning1__\" , \"message\": \"moveToPercentage %3.0f\"}", percent);
  client.publish(mqtt_topic_log, TempString);
  movingToTarget = true;
}