#include <WebServer.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include <string.h>

static const char* OTA_WEB_USERNAME = "admin";
static const char* OTA_WEB_PASSWORD = "SOSTITUIRE_CON_PASSWORD_LUNGA";
static const char* OTA_WEB_PASSWORD_PLACEHOLDER = "SOSTITUIRE_CON_PASSWORD_LUNGA";

static WebServer otaServer(80);
static bool otaUploadStarted = false;
static bool otaUploadRejected = false;
static bool otaUploadFailed = false;
static bool otaUploadUnauthorized = false;
static bool otaUpdateFinished = false;

static const char OTA_PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="it">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Aggiornamento ESP32</title>
  <style>
    body{font:16px sans-serif;max-width:36rem;margin:3rem auto;padding:0 1rem;color:#17221e}
    h1{font-size:1.5rem} form{display:grid;gap:1rem} button{padding:.7rem 1rem;width:max-content}
  </style>
</head>
<body>
  <h1>Aggiornamento firmware</h1>
  <form method="POST" action="/update" enctype="multipart/form-data">
    <label>File firmware .bin <input type="file" name="firmware" accept=".bin" required></label>
    <button type="submit">Carica e aggiorna</button>
  </form>
</body>
</html>
)rawliteral";

static bool otaAuthenticate() {
  if (strcmp(OTA_WEB_PASSWORD, OTA_WEB_PASSWORD_PLACEHOLDER) == 0) {
    otaServer.send(503, "text/plain", "Configura OTA_WEB_PASSWORD in OTAWeb.ino prima di usare l'OTA.");
    return false;
  }
  if (otaServer.authenticate(OTA_WEB_USERNAME, OTA_WEB_PASSWORD)) {
    return true;
  }
  otaServer.requestAuthentication();
  return false;
}

static bool otaCanStart() {
  return WiFi.status() == WL_CONNECTED &&
         digitalRead(RELAY_POWER) == LOW &&
      !movingToTarget &&
      !isMovingUp &&
      !isMovingDown &&
      !raisingInProgress &&
         !windAlarmActive &&
         LearningStateMachine == LEARNING_IDLE;
}

static void handleOtaUpload() {
  HTTPUpload& upload = otaServer.upload();
  if (strcmp(OTA_WEB_PASSWORD, OTA_WEB_PASSWORD_PLACEHOLDER) == 0) {
    otaUploadFailed = true;
    return;
  }
  if (!otaServer.authenticate(OTA_WEB_USERNAME, OTA_WEB_PASSWORD)) {
    otaUploadUnauthorized = true;
    return;
  }

  if (upload.status == UPLOAD_FILE_START) {
    otaUploadStarted = false;
    otaUploadRejected = false;
    otaUploadFailed = false;
    otaUploadUnauthorized = false;
    otaUpdateFinished = false;

    if (!otaCanStart()) {
      otaUploadRejected = true;
      return;
    }

    otaUploadStarted = Update.begin(UPDATE_SIZE_UNKNOWN);
    otaUploadFailed = !otaUploadStarted;
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (otaUploadStarted && !otaUploadFailed &&
        Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      otaUploadFailed = true;
    }
    esp_task_wdt_reset();
  } else if (upload.status == UPLOAD_FILE_END) {
    if (otaUploadStarted && !otaUploadFailed) {
      otaUpdateFinished = Update.end();
      otaUploadFailed = !otaUpdateFinished;
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    otaUploadFailed = true;
  }
}

static void handleOtaComplete() {
  if (strcmp(OTA_WEB_PASSWORD, OTA_WEB_PASSWORD_PLACEHOLDER) == 0) {
    otaServer.send(503, "text/plain", "Configura OTA_WEB_PASSWORD in OTAWeb.ino prima di usare l'OTA.");
    return;
  }
  if (otaUploadUnauthorized || !otaServer.authenticate(OTA_WEB_USERNAME, OTA_WEB_PASSWORD)) {
    otaServer.requestAuthentication();
    return;
  }

  otaServer.sendHeader("Connection", "close");
  if (otaUploadRejected) {
    otaServer.send(409, "text/plain", "Aggiornamento rifiutato: tenda in movimento, apprendimento o allarme attivo.");
    return;
  }
  if (!otaUploadStarted || otaUploadFailed || !otaUpdateFinished) {
    otaServer.send(500, "text/plain", "Aggiornamento non riuscito. Verificare il file .bin e riprovare.");
    return;
  }

  otaServer.send(200, "text/plain", "Aggiornamento completato. Riavvio in corso.");
  delay(250);
  ESP.restart();
}

void otaWebBegin() {
  otaServer.on("/", HTTP_GET, []() {
    if (!otaAuthenticate()) return;
    otaServer.send_P(200, "text/html", OTA_PAGE);
  });
  otaServer.on("/update", HTTP_POST, handleOtaComplete, handleOtaUpload);
  otaServer.begin();
  Serial.println("OTA web server avviato sulla porta 80");
}

void otaWebHandleClient() {
  otaServer.handleClient();
}