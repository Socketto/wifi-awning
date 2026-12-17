#include <WebServer.h>
#include <Update.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

static const char* OTA_WEB_USERNAME = "admin";
static const char BUILD_TIMESTAMP[] = __DATE__ " " __TIME__;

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
  <title>Configurazione tenda</title>
  <style>
    body{font:16px sans-serif;max-width:42rem;margin:2rem auto;padding:0 1rem;color:#17221e}
    h1{font-size:1.5rem}h2{font-size:1.2rem;margin-top:2rem}
    form{display:grid;gap:.8rem;margin:1rem 0 2rem}
    label{display:grid;gap:.3rem}input{font:inherit;padding:.55rem;max-width:100%}
    button{font:inherit;padding:.7rem 1rem;width:max-content}
    .build,.hint{color:#53645d}.check{display:flex;align-items:center}
  </style>
</head>
<body>
  <h1>Configurazione tenda</h1>
  <p class="build">Build firmware: <strong>%BUILD_TIMESTAMP%</strong></p>
  <p>%CONNECTION_STATUS%</p>
  <h2>Impostazioni Wi-Fi e MQTT</h2>
  <form method="POST" action="/settings">
    <label>Nome rete Wi-Fi (SSID)
      <input name="wifiSsid" maxlength="32" required value="%WIFI_SSID%">
    </label>
    <label>Password Wi-Fi
      <input name="wifiPassword" type="password" maxlength="63" autocomplete="new-password">
    </label>
    <label class="check"><input name="clearWifiPassword" type="checkbox" value="1"> Cancella la password Wi-Fi (rete aperta)</label>
    <label>Indirizzo broker MQTT
      <input name="mqttServer" maxlength="128" required value="%MQTT_SERVER%">
    </label>
    <label>Utente MQTT (opzionale)
      <input name="mqttUser" maxlength="128" value="%MQTT_USER%">
    </label>
    <label class="check"><input name="clearMqttUser" type="checkbox" value="1"> Cancella utente e password MQTT</label>
    <label>Password MQTT
      <input name="mqttPassword" type="password" maxlength="128" autocomplete="new-password">
    </label>
    <p class="hint">Le password salvate non vengono mostrate. Lascia i campi password vuoti per mantenerle.</p>
    <h2>Password pannello e aggiornamento</h2>
    <label>Nuova password pannello (almeno 12 caratteri)
      <input name="webPassword" type="password" minlength="12" maxlength="64" autocomplete="new-password" %WEB_PASSWORD_REQUIRED%>
    </label>
    <label>Conferma password pannello
      <input name="webPasswordConfirm" type="password" maxlength="64" autocomplete="new-password" %WEB_PASSWORD_REQUIRED%>
    </label>
    <p class="hint">Al primo avvio imposta una password. In seguito lasciala vuota per non cambiarla.</p>
    <button type="submit">Salva impostazioni e riavvia</button>
  </form>
  <h2>Aggiornamento firmware</h2>
  <form method="POST" action="/update" enctype="multipart/form-data">
    <label>File firmware .bin
      <input type="file" name="firmware" accept=".bin" required>
    </label>
    <button type="submit">Carica e aggiorna</button>
  </form>
</body>
</html>
)rawliteral";

static String htmlEscape(const String& value) {
  String escaped;
  escaped.reserve(value.length());
  for (size_t i = 0; i < value.length(); ++i) {
    switch (value[i]) {
      case '&': escaped += F("&amp;"); break;
      case '<': escaped += F("&lt;"); break;
      case '>': escaped += F("&gt;"); break;
      case '"': escaped += F("&quot;"); break;
      case '\'': escaped += F("&#39;"); break;
      default: escaped += value[i]; break;
    }
  }
  return escaped;
}

bool loadNetworkSettings() {
  Preferences networkPrefs;
  if (!networkPrefs.begin("network", true)) {
    Serial.println("Impossibile leggere la configurazione di rete");
    credentialsConfigured = false;
    return false;
  }

  networkSsid = networkPrefs.getString("wifiSsid", "");
  networkPassword = networkPrefs.getString("wifiPassword", "");
  mqttServer = networkPrefs.getString("mqttServer", "");
  mqttUser = networkPrefs.getString("mqttUser", "");
  mqttPassword = networkPrefs.getString("mqttPassword", "");
  webPassword = networkPrefs.getString("webPassword", "");
  networkPrefs.end();

  credentialsConfigured = networkSsid.length() > 0 &&
                          mqttServer.length() > 0 &&
                          webPassword.length() >= 12;
  return credentialsConfigured;
}

static bool otaAuthenticate() {
  if (!credentialsConfigured) return true;
  if (webPassword.length() >= 12 &&
      otaServer.authenticate(OTA_WEB_USERNAME, webPassword.c_str())) {
    return true;
  }
  otaServer.requestAuthentication();
  return false;
}

static bool otaCanStart() {
  return WiFi.getMode() != WIFI_OFF &&
         digitalRead(RELAY_POWER) == LOW &&
         !movingToTarget &&
         !isMovingUp &&
         !isMovingDown &&
         !raisingInProgress &&
         !windAlarmActive &&
         LearningStateMachine == LEARNING_IDLE;
}

static void handleSettingsPage() {
  if (!otaAuthenticate()) return;

  String page = FPSTR(OTA_PAGE);
  page.replace("%BUILD_TIMESTAMP%", BUILD_TIMESTAMP);
  page.replace("%CONNECTION_STATUS%",
               credentialsConfigured
                   ? "Connesso alla rete configurata. Accedi con utente admin e password pannello."
                   : "Modalita configurazione iniziale. Connettiti all'access point Awning-Setup (password: TendaSetup2026).");
  page.replace("%WIFI_SSID%", htmlEscape(networkSsid));
  page.replace("%MQTT_SERVER%", htmlEscape(mqttServer));
  page.replace("%MQTT_USER%", htmlEscape(mqttUser));
  page.replace("%WEB_PASSWORD_REQUIRED%", credentialsConfigured ? "" : "required");
  otaServer.sendHeader("Cache-Control", "no-store");
  otaServer.send(200, "text/html; charset=utf-8", page);
}

static void sendSettingsError(int status, const char* message) {
  otaServer.send(status, "text/plain; charset=utf-8", message);
}

static void handleSettingsSave() {
  if (!otaAuthenticate()) return;

  String newSsid = otaServer.arg("wifiSsid");
  String newMqttServer = otaServer.arg("mqttServer");
  if (newSsid.length() == 0 || newSsid.length() > 32 ||
      newMqttServer.length() == 0 || newMqttServer.length() > 128) {
    sendSettingsError(400, "SSID e broker MQTT sono obbligatori e devono rispettare la lunghezza massima.");
    return;
  }

  String newWifiPassword = networkPassword;
  String newMqttUser = mqttUser;
  String newMqttPassword = mqttPassword;
  if (otaServer.hasArg("clearWifiPassword")) {
    newWifiPassword = "";
  } else if (otaServer.arg("wifiPassword").length() > 0) {
    newWifiPassword = otaServer.arg("wifiPassword");
  }
  if (otaServer.hasArg("clearMqttUser")) {
    newMqttUser = "";
    newMqttPassword = "";
  } else {
    if (otaServer.arg("mqttUser").length() > 0) newMqttUser = otaServer.arg("mqttUser");
    if (otaServer.arg("mqttPassword").length() > 0) newMqttPassword = otaServer.arg("mqttPassword");
  }
  if (newMqttUser.length() > 128 || newMqttPassword.length() > 128) {
    sendSettingsError(400, "Utente e password MQTT non possono superare 128 caratteri.");
    return;
  }

  String newWebPassword = webPassword;
  String submittedWebPassword = otaServer.arg("webPassword");
  if (submittedWebPassword.length() > 0) {
    if (submittedWebPassword.length() < 12 || submittedWebPassword.length() > 64 ||
        submittedWebPassword != otaServer.arg("webPasswordConfirm")) {
      sendSettingsError(400, "La password pannello deve avere almeno 12 caratteri e coincidere con la conferma.");
      return;
    }
    newWebPassword = submittedWebPassword;
  } else if (!credentialsConfigured) {
    sendSettingsError(400, "Imposta una password pannello di almeno 12 caratteri.");
    return;
  }

  Preferences networkPrefs;
  if (!networkPrefs.begin("network", false)) {
    sendSettingsError(500, "Impossibile salvare la configurazione.");
    return;
  }
  size_t ssidBytes = networkPrefs.putString("wifiSsid", newSsid);
  size_t wifiPasswordBytes = networkPrefs.putString("wifiPassword", newWifiPassword);
  size_t serverBytes = networkPrefs.putString("mqttServer", newMqttServer);
  size_t userBytes = networkPrefs.putString("mqttUser", newMqttUser);
  size_t mqttPasswordBytes = networkPrefs.putString("mqttPassword", newMqttPassword);
  size_t webPasswordBytes = networkPrefs.putString("webPassword", newWebPassword);
  bool saved = ssidBytes > 0 && wifiPasswordBytes > 0 &&
               serverBytes > 0 && userBytes > 0 &&
               mqttPasswordBytes > 0 && webPasswordBytes > 0;
  networkPrefs.end();
  if (!saved) {
    sendSettingsError(500, "Salvataggio incompleto della configurazione.");
    return;
  }

  otaServer.send(200, "text/plain; charset=utf-8", "Impostazioni salvate. Riavvio in corso.");
  delay(300);
  ESP.restart();
}

static void handleOtaUpload() {
  HTTPUpload& upload = otaServer.upload();
  if (credentialsConfigured &&
      !otaServer.authenticate(OTA_WEB_USERNAME, webPassword.c_str())) {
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
  if (otaUploadUnauthorized ||
      (credentialsConfigured &&
       !otaServer.authenticate(OTA_WEB_USERNAME, webPassword.c_str()))) {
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
  otaServer.on("/", HTTP_GET, handleSettingsPage);
  otaServer.on("/settings", HTTP_POST, handleSettingsSave);
  otaServer.on("/update", HTTP_POST, handleOtaComplete, handleOtaUpload);
  otaServer.begin();
  Serial.println("Pannello web avviato sulla porta 80");
}

void otaWebHandleClient() {
  otaServer.handleClient();
}
