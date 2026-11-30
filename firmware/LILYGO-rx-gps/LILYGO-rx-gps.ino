/*
 * Receptor LoRa - LilyGO T-Beam V1.2
 * ------------------------------------------------------
 * Recibe paquetes del nodo GPS:
 *   DEVICE_ID,epoch_utc,lat,lng,satelites,hdop
 * Responde con un ACK:
 *   ACK,DEVICE_ID,epoch_utc
 * y muestra la medida por el puerto serie.
 *
 * Si el transmisor reenvia una medida cuyo ACK se perdio, el receptor
 * vuelve a confirmarla pero no la muestra otra vez como nueva.
 */

#include <SPI.h>
#include <LoRa.h>
#include <time.h>

// Pines LilyGO T-Beam V1.2
#define LORA_SCK   5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_SS    18
#define LORA_RST   23
#define LORA_DIO0  26

#define LORA_FREQ 433E6

#define ACK_DELAY_MS  40   // deja que el transmisor pase a modo recepcion

// Memoria de las ultimas medidas recibidas (para detectar duplicados)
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

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println("Iniciando receptor LoRa...");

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

  Serial.println("Receptor iniciado");
  Serial.println("Esperando paquetes...\n");
}

void loop() {

  int packetSize = LoRa.parsePacket();

  if (packetSize) {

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
}
