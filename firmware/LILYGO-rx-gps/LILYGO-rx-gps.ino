/*
 * Receptor LoRa + MQTT - LilyGO T-Beam V1.2 (ESP32)
 * ------------------------------------------------------
 * LoRa:
 *   Recibe  DEVICE_ID,epoch_utc,lat,lng,satelites,hdop
 *   Responde ACK,DEVICE_ID,epoch_utc
 *
 * MQTT (QoS 1):
 *   - Cada medida nueva se guarda en una cola. NO se sube al momento:
 *     se espera a que pasen QUIET_MS sin recibir nada nuevo (por si el
 *     transmisor esta vaciando su cola de pendientes) y entonces se
 *     suben todas, de una en una, esperando el PUBACK de cada una.
 *       topic:   telemetry/receivers/<RX_ID>/gps
 *       payload: GPS01,1796132779,8.626914,-71.137977,4,3.6
 *   - Si pasan HEARTBEAT_MS sin recibir paquetes, se envia un heartbeat
 *       topic:   telemetry/receivers/<RX_ID>/heartbeat
 *       payload: <RX_ID>
 *
 * Usa el cliente ESP-MQTT que ya viene con el core de ESP32 para Arduino
 * (2.x y 3.x), no hace falta instalar librerias adicionales.
 */

#include <SPI.h>
#include <LoRa.h>
#include <time.h>
#include <WiFi.h>
#include <mqtt_client.h>

// ======================= CONFIGURACION =======================
#define RX_ID          "RX01"            // identificador de este receptor

#define WIFI_SSID      "Vultur"
#define WIFI_PASS      "STVultur*."

#define MQTT_HOST      "192.168.1.119"
#define MQTT_PORT      1883
#define MQTT_USER      ""                // dejar vacio si el broker no pide usuario
#define MQTT_PASS      ""

#define QUIET_MS          15000UL        // silencio LoRa requerido antes de subir al broker
#define HEARTBEAT_MS      (5UL * 60UL * 1000UL)  // heartbeat tras 5 min sin paquetes
#define PUBACK_TIMEOUT_MS 5000UL         // espera maxima del PUBACK antes de reintentar
// =============================================================

// Pines LilyGO T-Beam V1.2
#define LORA_SCK   5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_SS    18
#define LORA_RST   23
#define LORA_DIO0  26

#define LORA_FREQ 433E6

#define ACK_DELAY_MS  40   // deja que el transmisor pase a modo recepcion

// ---------------------------------------------------------------
// Anti-duplicados LoRa
// ---------------------------------------------------------------
#define SEEN_SIZE 64
struct Seen {
  char     id[16];
  uint32_t ts;
};
Seen     seen[SEEN_SIZE];
uint8_t  seenNext = 0;

bool yaRecibida(const String &id, uint32_t ts) {
  for (uint8_t i = 0; i < SEEN_SIZE; i++) {
    if (seen[i].ts == ts && id.equals(seen[i].id)) return true;
  }
  return false;
}

void marcarRecibida(const String &id, uint32_t ts) {
  id.toCharArray(seen[seenNext].id, sizeof(seen[seenNext].id));
  seen[seenNext].ts = ts;
  seenNext = (seenNext + 1) % SEEN_SIZE;
}

// ---------------------------------------------------------------
// Cola de mensajes pendientes de subir a MQTT
// ---------------------------------------------------------------
#define MQ_SIZE     300     // medidas en espera si no hay conexion al broker
#define MSG_MAXLEN  96

struct Msg { char text[MSG_MAXLEN]; };
Msg      mq[MQ_SIZE];
uint16_t qHead = 0, qCount = 0;

// Estado de la publicacion en curso (un mensaje a la vez)
int           awaitingId  = -1;      // msg_id MQTT esperando PUBACK (-1 = ninguno)
unsigned long awaitStart  = 0;
volatile int  ackedMsgId  = -1;      // lo escribe el evento MQTT
volatile bool mqttConnected = false;

void queuePush(const char *text) {
  if (qCount == MQ_SIZE) {           // llena: descarta la mas antigua
    qHead = (qHead + 1) % MQ_SIZE;
    qCount--;
    awaitingId = -1;
  }
  strncpy(mq[(qHead + qCount) % MQ_SIZE].text, text, MSG_MAXLEN - 1);
  mq[(qHead + qCount) % MQ_SIZE].text[MSG_MAXLEN - 1] = '\0';
  qCount++;
}

void queuePop() {
  qHead = (qHead + 1) % MQ_SIZE;
  qCount--;
}

// ---------------------------------------------------------------
// MQTT (ESP-MQTT)
// ---------------------------------------------------------------
esp_mqtt_client_handle_t mqttClient = NULL;
bool   mqttStarted = false;
String mqttUri, topicGps, topicHb;

unsigned long lastRxMs       = 0;   // ultimo paquete LoRa recibido
unsigned long lastActivityMs = 0;   // ultimo paquete LoRa o heartbeat enviado
bool          uploading      = false;

static void mqttEvent(void *args, esp_event_base_t base, int32_t eventId, void *eventData) {
  esp_mqtt_event_handle_t ev = (esp_mqtt_event_handle_t)eventData;
  switch ((esp_mqtt_event_id_t)eventId) {
    case MQTT_EVENT_CONNECTED:
      mqttConnected = true;
      Serial.println("[MQTT] Conectado al broker");
      break;
    case MQTT_EVENT_DISCONNECTED:
      mqttConnected = false;
      Serial.println("[MQTT] Desconectado del broker");
      break;
    case MQTT_EVENT_PUBLISHED:
      ackedMsgId = ev->msg_id;       // PUBACK recibido
      break;
    default:
      break;
  }
}

void iniciarMqtt() {
  mqttUri  = String("mqtt://") + MQTT_HOST + ":" + String(MQTT_PORT);
  topicGps = String("telemetry/receivers/") + RX_ID + "/gps";
  topicHb  = String("telemetry/receivers/") + RX_ID + "/heartbeat";

  esp_mqtt_client_config_t cfg = {};
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  cfg.broker.address.uri    = mqttUri.c_str();
  cfg.credentials.client_id = RX_ID;
  if (strlen(MQTT_USER)) {
    cfg.credentials.username      = MQTT_USER;
    cfg.authentication.password   = MQTT_PASS;
  }
  cfg.session.keepalive = 30;
#else
  cfg.uri       = mqttUri.c_str();
  cfg.client_id = RX_ID;
  if (strlen(MQTT_USER)) {
    cfg.username = MQTT_USER;
    cfg.password = MQTT_PASS;
  }
  cfg.keepalive = 30;
#endif

  mqttClient = esp_mqtt_client_init(&cfg);
  esp_mqtt_client_register_event(mqttClient, MQTT_EVENT_ANY, mqttEvent, NULL);
  esp_mqtt_client_start(mqttClient);
  mqttStarted = true;
  Serial.print("[MQTT] Cliente iniciado -> ");
  Serial.println(mqttUri);
}

void procesarMqtt() {
  unsigned long now = millis();

  // Arranca el cliente MQTT cuando ya hay WiFi (reconecta solo despues)
  if (!mqttStarted && WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] Conectado, IP: ");
    Serial.println(WiFi.localIP());
    iniciarMqtt();
  }

  // 1) PUBACK de la medida en curso
  if (awaitingId >= 0) {
    if (ackedMsgId == awaitingId) {
      Serial.print("[MQTT] Subido: ");
      Serial.println(mq[qHead].text);
      queuePop();
      awaitingId = -1;
      ackedMsgId = -1;
      Serial.print("[MQTT] Quedan ");
      Serial.println(qCount);
      if (qCount == 0) {
        uploading = false;
        Serial.println("[MQTT] Cola vacia");
      }
    } else if (now - awaitStart > PUBACK_TIMEOUT_MS) {
      Serial.println("[MQTT] Sin PUBACK, se reintenta");
      awaitingId = -1;
    }
  }

  // 2) Subida: solo tras QUIET_MS sin recibir nada por LoRa
  if (awaitingId < 0 && mqttConnected && qCount > 0 && (now - lastRxMs) >= QUIET_MS) {
    if (!uploading) {
      uploading = true;
      Serial.print("[MQTT] Silencio en LoRa, subiendo ");
      Serial.print(qCount);
      Serial.println(" medida(s)...");
    }
    int id = esp_mqtt_client_publish(mqttClient, topicGps.c_str(), mq[qHead].text, 0, 1, 0);
    if (id > 0) {
      awaitingId = id;
      awaitStart = now;
    }
  }

  // 3) Heartbeat tras HEARTBEAT_MS sin paquetes (no interrumpe una subida)
  if (awaitingId < 0 && mqttConnected && qCount == 0 && (now - lastActivityMs) >= HEARTBEAT_MS) {
    int id = esp_mqtt_client_publish(mqttClient, topicHb.c_str(), RX_ID, 0, 1, 0);
    if (id > 0) {
      lastActivityMs = now;
      Serial.println("[MQTT] Heartbeat enviado");
    }
  }
}

// ---------------------------------------------------------------
// LoRa
// ---------------------------------------------------------------

// Divide "a,b,c,..." en campos. Devuelve cuantos encontro (max maxFields).
int splitCSV(const String &s, String *out, int maxFields) {
  int n = 0, start = 0;
  while (n < maxFields) {
    int comma = s.indexOf(',', start);
    if (comma < 0) {
      out[n++] = s.substring(start);
      break;
    }
    out[n++] = s.substring(start, comma);
    start = comma + 1;
  }
  return n;
}

void enviarAck(const String &id, uint32_t ts) {
  delay(ACK_DELAY_MS);
  LoRa.beginPacket();
  LoRa.print("ACK,");
  LoRa.print(id);
  LoRa.print(",");
  LoRa.print(ts);
  LoRa.endPacket();
  LoRa.receive();   // vuelve a escuchar
}

void procesarLoRa() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  String receivedText = "";
  while (LoRa.available()) {
    receivedText += (char)LoRa.read();
  }

  int   rssi = LoRa.packetRssi();
  float snr  = LoRa.packetSnr();

  Serial.println("==============================");

  Serial.print("Paquete recibido (");
  Serial.print(packetSize);
  Serial.println(" bytes)");

  Serial.println("Contenido:");
  Serial.println(receivedText);

  // Esperado: DEVICE_ID,epoch,lat,lng,sats,hdop
  String f[6];
  int n = splitCSV(receivedText, f, 6);

  if (n == 6 && f[1].toInt() > 0) {
    String   id = f[0];
    uint32_t ts = (uint32_t)strtoul(f[1].c_str(), NULL, 10);

    bool duplicada = yaRecibida(id, ts);
    if (!duplicada) marcarRecibida(id, ts);

    time_t t = (time_t)ts;
    struct tm tmUtc;
    gmtime_r(&t, &tmUtc);
    char fecha[32];
    strftime(fecha, sizeof(fecha), "%Y-%m-%d %H:%M:%S", &tmUtc);

    Serial.print("Nodo:      "); Serial.println(id);
    Serial.print("Hora UTC:  "); Serial.println(fecha);
    Serial.print("Latitud:   "); Serial.println(f[2]);
    Serial.print("Longitud:  "); Serial.println(f[3]);
    Serial.print("Satelites: "); Serial.println(f[4]);
    Serial.print("HDOP:      "); Serial.println(f[5]);
    if (duplicada) Serial.println("(duplicado: ya recibido antes, solo se re-confirma)");

    enviarAck(id, ts);
    Serial.println("ACK enviado");

    // Cualquier paquete valido reinicia las esperas (incluso un duplicado)
    lastRxMs       = millis();
    lastActivityMs = lastRxMs;

    if (!duplicada) {
      if (receivedText.length() < MSG_MAXLEN) {
        queuePush(receivedText.c_str());
        Serial.print("En cola para MQTT: ");
        Serial.println(qCount);
      } else {
        Serial.println("Mensaje demasiado largo, no se encola para MQTT");
      }
    }
  } else {
    Serial.println("Formato no reconocido, sin ACK");
  }

  Serial.print("RSSI: ");
  Serial.print(rssi);
  Serial.println(" dBm");

  Serial.print("SNR: ");
  Serial.print(snr);
  Serial.println(" dB");

  Serial.println("==============================\n");
}

// ---------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------
void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.print("Iniciando receptor ");
  Serial.println(RX_ID);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("Error al iniciar LoRa");
    while (true);
  }

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(6);
  LoRa.enableCrc();
  LoRa.receive();

  // WiFi sin bloquear: LoRa funciona aunque no haya red
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  lastRxMs = lastActivityMs = millis();

  Serial.println("Receptor iniciado");
  Serial.println("Esperando paquetes...\n");
}

void loop() {
  procesarLoRa();
  procesarMqtt();
}