# Guida al Sistema di Controllo Automatico per Tenda da Sole

## Panoramica del Sistema

Questo documento descrive il funzionamento di un sistema di controllo automatico per tenda da sole basato su microcontrollore ESP32. Il sistema offre controllo intelligente, monitoraggio ambientale e funzioni di sicurezza avanzate per la gestione automatica di una tenda da sole.

### Caratteristiche Principali
- 🌐 **Controllo WiFi/MQTT** - Gestione remota via rete
- 🌬️ **Sensore di vento** - Protezione automatica dalle raffiche
- ⚡ **Monitoraggio corrente** - Rilevamento sovraccarichi e fine corsa
- 📱 **Display LCD** - Visualizzazione stato locale
- 🕐 **Controllo temporizzato** - Chiusura automatica serale
- 🔧 **Auto-apprendimento** - Calibrazione automatica dei tempi
- 🚨 **Sistema di allarmi** - Notifiche di stato e problemi

---

## Componenti Hardware

### Microcontrollore
- **ESP32** - Modulo WiFi integrato con capacità dual-core

### Sensori e Input
- **Sensore di vento (Pin 13)** - Anemometro digitale per rilevamento raffiche
- **Sensore di corrente (Pin 32)** - Monitoraggio consumo motore
- **Pulsante SU (Pin 34)** - Controllo manuale apertura
- **Pulsante GIÙ (Pin 35)** - Controllo manuale chiusura

### Attuatori e Output
- **Relè Potenza (Pin 23)** - Alimentazione motore tenda
- **Relè Direzione (Pin 2)** - Selezione direzione rotazione
- **LED Verde (Pin 27)** - Indicatore stato normale
- **LED Rosso (Pin 26)** - Indicatore allarme
- **Display LCD I2C** - Schermo informazioni locale (indirizzo 0x27)

### Interfacce di Comunicazione
- **WiFi** - Connessione rete domestica
- **I2C** - Comunicazione con display LCD
- **MQTT** - Protocollo messaggistica per controllo remoto

---

## Funzionalità del Sistema

### 1. Controllo Automatico del Vento

#### Monitoraggio Continuo
Il sistema monitora costantemente la velocità del vento tramite un anemometro:
- **Frequenza controllo**: Ogni 3 secondi
- **Soglia allarme**: Configurabile (default 40 impulsi/3sec)
- **Reazione**: Chiusura automatica immediata

#### Algoritmo di Protezione
```
SE vento > soglia_configurata:
    1. Attiva allarme vento
    2. Inizia chiusura immediata tenda
    3. Blocca comandi apertura per 7 minuti
    4. Invia notifica MQTT
```

### 2. Monitoraggio della Corrente

#### Rilevamento Fine Corsa
Il sistema utilizza il consumo del motore per determinare quando la tenda ha raggiunto fine corsa:
- **Corrente normale**: ~730 unità ADC
- **Corrente sotto sforzo**: ~850 unità ADC
- **Soglia rilevamento**: Calcolata automaticamente

#### Protezione Sovraccarico
- Monitora consumi anomali ogni 500ms
- Invia allarmi in caso di sovracorrente
- Previene danni al motore

### 3. Controllo Temporizzato

#### Chiusura Serale Automatica
- **Orario default**: 19:30 (configurabile)
- **Controllo giornaliero**: Verifica automatica
- **Condizioni**: Solo se non è attivo allarme vento
- **Notifica**: Messaggio MQTT di conferma

### 4. Modalità di Apprendimento

Il sistema offre due modalità di calibrazione automatica:

#### Apprendimento Automatico (`learn`)
1. **Fase 1**: Calibrazione sensore corrente
   - Movimenti di test per determinare soglie
   - Calcolo automatico valori normali/sotto sforzo
2. **Fase 2**: Misurazione tempi apertura/chiusura
   - Apertura completa con rilevamento fine corsa
   - Chiusura completa con rilevamento fine corsa
   - Salvataggio automatico parametri

#### Apprendimento Manuale (`learn2`)
1. **Controllo manuale**: Operatore guida la tenda alla posizione completamente aperta
2. **Misurazione**: Sistema registra il tempo di chiusura manuale
3. **Configurazione**: Imposta tempi uguali per apertura/chiusura

### 5. Controllo di Posizione

#### Sistema di Posizionamento
- **Tracciamento continuo**: Calcola posizione basata su tempo di movimento
- **Precisione**: Posizionamento percentuale (0-100%)
- **Comando**: `set XX` dove XX è la percentuale desiderata

#### Calcolo Posizione
```
posizione_attuale = (tempo_movimento / tempo_totale_apertura) × 100
```

---

## Interfacce di Controllo

### 1. Controllo Locale

#### Pulsanti Fisici
- **Pulsante SU**: Apertura tenda (con debounce 50ms)
- **Pulsante GIÙ**: Chiusura tenda (con debounce 50ms)
- **Funzionamento**: Pressione continua = movimento continuo

#### Display LCD (16x4 caratteri)
- **Riga 1**: Velocità vento attuale
- **Riga 2**: Stato operativo (Fermo/UP/DOWN/Allarme)
- **Riga 3**: Valore corrente sensore
- **Riga 4**: Countdown allarme (se attivo)

#### Indicatori LED
- **LED Verde**: 
  - Lampeggio lento = Funzionamento normale
  - Spento = In movimento o allarme
- **LED Rosso**:
  - Lampeggio rapido = Allarme vento attivo
  - Spento = Funzionamento normale

### 2. Controllo Remoto MQTT

#### Topic di Comando (`awning/command`)
Comandi disponibili:
```
learn          # Avvia apprendimento automatico
learn2         # Avvia apprendimento manuale  
set 75         # Posiziona tenda al 75%
setDuration 30000  # Imposta durata movimento (5-120 sec)
setTick 50     # Imposta soglia vento (10-200 impulsi)
state          # Richiedi stato attuale
current        # Richiedi valore corrente
wind           # Richiedi velocità vento
info           # Richiedi informazioni complete
endday         # Forza chiusura serale
reboot         # Riavvia sistema
```

#### Topic di Stato (`awning/state`)
Messaggio JSON ogni 10 minuti:
```json
{
  "wind": 15,           // Velocità vento max nel periodo
  "WiFi_signal": 85,    // Potenza segnale WiFi (%)
  "position": 60        // Posizione tenda (%)
}
```

#### Topic Allarmi (`awning/alarm`)
Notifiche automatiche:
```json
{
  "wind": 45,
  "state": "WIND ALARM"
}
```

#### Topic Informazioni (`awning/info`)
Risposta a comando `info`:
```json
{
  "openDuration": 25000,      // Tempo apertura completa (ms)
  "closeDuration": 23000,     // Tempo chiusura completa (ms) 
  "actualPositionTime": 12500, // Posizione attuale (ms)
  "targetMoveDuration": 15000, // Target movimento (ms)
  "WIND_TICK_THRESHOLD": 40,  // Soglia vento
  "currentNormal": 730,       // Corrente a riposo
  "currentRun": 850,          // Corrente sotto carico
  "CURRENT_THRESHOLD": 790,   // Soglia rilevamento
  "WiFi_signal": 82          // Segnale WiFi (%)
}
```

---

## Funzioni di Sicurezza

### 1. Protezione Vento
- **Monitoraggio continuo**: Controllo ogni 3 secondi
- **Soglia configurabile**: Default 40 impulsi/periodo
- **Azione immediata**: Chiusura automatica
- **Blocco temporaneo**: 7 minuti di attesa prima di permettere riapertura
- **Reset automatico**: Dopo 7 minuti senza vento eccessivo

### 2. Protezione Elettrica
- **Monitoraggio corrente**: Controllo continuo consumo motore
- **Rilevamento sovraccarico**: Alert per consumi anomali
- **Protezione fine corsa**: Stop automatico a corrente zero
- **Timeout sicurezza**: Limite massimo tempo movimento (60-90 secondi)

### 3. Sicurezza Rete
- **Validazione input**: Controllo tutti i comandi ricevuti
- **Range validation**: Verifica valori entro limiti ammessi
- **Autenticazione MQTT**: Credenziali protette
- **Exponential backoff**: Riconnessione intelligente in caso di problemi rete

### 4. Watchdog System
- **Timeout hardware**: 30 secondi
- **Reset automatico**: In caso di blocco software
- **Operazioni non-bloccanti**: Tutto il codice è asincrono
- **Gestione overflow**: Protezione da overflow del timer millis()

---

## Configurazione e Setup

### 1. Parametri di Rete
Le credenziali Wi-Fi e MQTT non sono incluse nel firmware sorgente. Al primo avvio, o quando non esiste una configurazione valida, la scheda crea l'access point protetto `Awning-Setup` (password `TendaSetup2026`). Collegarsi all'access point e aprire `http://192.168.4.1`; inserire SSID, broker MQTT e una password pannello di almeno 12 caratteri. Utente e password MQTT sono facoltativi.

La configurazione viene salvata nella memoria NVS dell'ESP32. Dopo il salvataggio la scheda si riavvia e si connette alla rete configurata. La stessa pagina web permette di modificare le impostazioni e aggiornare il firmware; per accedervi sulla rete Wi-Fi usare l'utente `admin` e la password pannello. Le password salvate non vengono visualizzate; lasciare vuoto un campo password per mantenerla invariata. L'access point iniziale utilizza una password predefinita: configurare la scheda in un luogo fidato e cambiare la password pannello al primo accesso.

### 2. Aggiornamento firmware via web (OTA)
1. Compilare e caricare lo sketch via USB almeno una volta. Per la prima configurazione connettersi all'access point `Awning-Setup` e aprire `http://192.168.4.1`.
2. Eseguire `tools/ota_upload.bat <IP-ESP32>`. Al primo avvio lo script scarica Arduino CLI e installa le versioni fissate del core ESP32 e delle librerie, poi compila e carica il firmware. La password pannello viene richiesta senza mostrarla a schermo.
3. Per compilare senza caricare, eseguire `tools/ota_upload.bat --build-only`. Il binario viene creato in `Firmware/build/`, esclusa da Git.
4. Su un altro PC, copiare il `.bin` in modo sicuro e usare `tools/ota_upload.bat <IP-ESP32> --image <percorso-file.bin>`; non è necessario trasferire file contenenti credenziali.

La pagina mostra data e ora di compilazione del firmware. L'upload viene rifiutato se il motore è alimentato, l'apprendimento è attivo o è attivo un allarme. Al primo avvio dell'immagine aggiornata il firmware la conferma tramite ESP-IDF, annullando il rollback automatico. Il pannello usa HTTP senza TLS: usarlo solo su una rete locale fidata e non esporre la porta 80 a Internet.

### 3. Parametri Temporizzazione
```cpp
AUTO_CLOSE_HOUR = 19      // Ora chiusura automatica
AUTO_CLOSE_MINUTE = 30    // Minuto chiusura automatica
WIND_CHECK_INTERVAL = 3000    // Intervallo controllo vento (ms)
WIND_TICK_THRESHOLD = 40      // Soglia allarme vento
```

### 4. Soglie Sensori
```cpp
CURRENT_THRESHOLD = 820       // Soglia rilevamento corrente
CURRENT_ZERO_DELAY = 500     // Ritardo conferma corrente zero
MAX_RETRY_DELAY = 30000      // Massimo ritardo riconnessione
```

### 5. Calibrazione Iniziale

#### Prima Installazione
1. **Collegamento hardware**: Verificare tutti i collegamenti
2. **Test componenti**: Controllare display, LED, pulsanti
3. **Configurazione rete**: Impostare credenziali WiFi/MQTT
4. **Apprendimento**: Eseguire comando `learn` per calibrazione automatica

#### Verifica Funzionamento
1. **Test manuale**: Provare pulsanti locali
2. **Test remoto**: Verificare comandi MQTT
3. **Test vento**: Simulare allarme vento
4. **Test posizionamento**: Provare comandi `set XX`

---

## Modalità Operative

### 1. Funzionamento Normale
- Monitor continuo sensori
- Risposta a comandi locali e remoti
- Invio stato periodico via MQTT
- LED verde con lampeggio lento

### 2. Modalità Allarme Vento
- LED rosso lampeggiante
- Movimento forzato verso chiusura
- Blocco comandi apertura (7 minuti)
- Messaggi allarme via MQTT

### 3. Modalità Apprendimento
- Sistema in fase di calibrazione
- Movimenti automatici per test
- Misurazione tempi e correnti
- Salvataggio parametri in memoria non volatile

### 4. Modalità Manutenzione
- Controllo solo tramite pulsanti locali
- Disabilitazione controlli automatici
- Accesso diretto per test e calibrazione

---

## Diagnosi e Risoluzione Problemi

### Problemi Comuni

#### Tenda non si muove
1. **Verificare**: Alimentazione e collegamenti relè
2. **Controllare**: Valore corrente sul display
3. **Testare**: Pulsanti locali funzionanti
4. **Comando**: `current` per diagnostica

#### Allarmi vento continui
1. **Verificare**: Collegamento anemometro
2. **Controllare**: Soglia configurata (`info`)
3. **Regolare**: Comando `setTick XX`
4. **Testare**: Comando `wind` per lettura

#### Problemi connessione
1. **WiFi**: Verifica segnale (`info` → WiFi_signal)
2. **MQTT**: Controllo server e credenziali
3. **Reset**: Comando `reboot` se necessario

#### Posizionamento impreciso
1. **Ricalibrazione**: Comando `learn`
2. **Durata manuale**: Comando `setDuration XXXXX`
3. **Verifica**: Comando `info` per parametri

### Log di Diagnostica
Il sistema invia messaggi dettagliati al topic `bot_log` per:
- Eventi di startup e riconnessione
- Errori e allarmi
- Cambi di stato significativi
- Conferme operazioni

---

## Specifiche Tecniche

### Requisiti Alimentazione
- **Tensione**: 12-24V DC per motore tenda
- **ESP32**: 3.3V/5V (da alimentatore esterno)
- **Consumo**: ~50mA in standby, ~2-5A durante movimento

### Specifiche Ambientali
- **Temperatura**: -10°C ÷ +60°C
- **Umidità**: 10-90% non condensante
- **Protezione**: IP20 (installazione in quadro protetto)

### Comunicazione
- **WiFi**: 802.11 b/g/n 2.4GHz
- **Range**: Dipende da router e ostacoli
- **MQTT**: V3.1.1, QoS 0
- **Porta**: 1883 (standard MQTT)

### Memoria e Storage
- **Parametri**: Salvati in memoria EEPROM
- **Persistenza**: Mantenimento dati dopo spegnimento
- **Backup**: Reset a valori default se corruzione

---

## Per Iniziare

### Installazione Base
1. **Montaggio hardware** secondo schema elettrico
2. **Configurazione credenziali** dal pannello accessibile tramite l'access point `Awning-Setup`
3. **Prima accensione** e verifica LED/display
4. **Test connessione** WiFi e MQTT
5. **Calibrazione automatica** con comando `learn`

### Configurazione MQTT Broker
Esempio con Mosquitto:
```bash
# Installazione Mosquitto
sudo apt install mosquitto mosquitto-clients

# Configurazione utente
sudo mosquitto_passwd -c /etc/mosquitto/passwd utente_mqtt

# Test connessione
mosquitto_pub -h localhost -t awning/command -m "state" -u utente_mqtt -P password
```

### Test Iniziali
```bash
# Stato sistema
mosquitto_pub -t awning/command -m "info"

# Test posizionamento
mosquitto_pub -t awning/command -m "set 50"

# Test apprendimento
mosquitto_pub -t awning/command -m "learn"
```

---

**Nota**: Questa guida copre le funzionalità principali del sistema. Per modifiche al codice o configurazioni avanzate, consultare la documentazione tecnica del codice sorgente.