/*
 * Nodo GPS solar - nRF52840 + RA-02 (SX1278) + NEO-6M
 * ------------------------------------------------------
 * Cada intervalo: enciende el GPS, obtiene fix y lee la hora UTC de los
 * satelites, e intenta enviar la medida al receptor por LoRa.
 *
 *  - El receptor responde con un ACK. Si no llega, la medida se guarda
 *    en una cola (RAM) y se reintentara en los siguientes intervalos.
 *  - Si la medida nueva SI es confirmada, se aprovecha el enlace para
 *    enviar las medidas pendientes (de la mas antigua a la mas nueva)
 *    hasta vaciar la cola o hasta que una falle.
 *  - Si no hay fix en un intervalo, igualmente se intenta vaciar la cola.
 *
 * Formato del paquete (CSV):
 *   DEVICE_ID,epoch_utc,lat,lng,satelites,hdop
 *
 * Formato del ACK que debe devolver el receptor:
 *   ACK,DEVICE_ID,epoch_utc
 *
 * El epoch_utc (segundos desde 1970, hora de los satelites) identifica
 * cada medida de forma unica, por eso se usa tambien como numero de ACK.
 *
 * Requiere la libreria TinyGPS++ (Mikal Hart).
 */

#include <SPI.h>
#include <LoRa.h>
#include <TinyGPS++.h>
#include <SoftwareSerial.h>

// --- Identificador de este nodo ---
#define DEVICE_ID  "GPS01"

// --- Pines SPI custom (nRF52840) - LoRa ---
#define LORA_MISO   P0_02
#define LORA_MOSI   P1_15
#define LORA_SCK    P1_11
#define LORA_NSS    P1_13
#define LORA_RST    P0_09
#define LORA_DIO0   P0_29
#define LORA_FREQUENCY  433E6

// --- Pines GPS ---
#define GPS_RX_PIN  P0_08   // <- a este pin del MCU llega el TX del GPS
#define GPS_TX_PIN  P0_06   // <- este pin del MCU va al RX del GPS
#define GPS_BAUD    9600

#define GPS_POWER_PIN  P1_06
#define GPS_POWER_ON   LOW
#define GPS_POWER_OFF  1

#define TX_INTERVAL_MS        (15UL * 60UL * 1000UL)  // intervalo normal: 15 minutos
#define GPS_RETRY_INTERVAL_MS (3UL * 60UL * 1000UL)   // reintento tras NOFIX
#define GPS_FIX_TIMEOUT_MS    120000UL                // maximo esperando fix

// --- Confirmacion (ACK) y cola de pendientes ---
#define ACK_TIMEOUT_MS   1500   // espera del ACK tras cada envio
#define MAX_TRIES        3      // intentos por paquete antes de darlo por fallido
#define MAX_PENDING      500    // medidas guardadas (~5 dias a 15 min). Si se llena, se descarta la mas antigua

// Pon en 1 solo mientras depuras
#define DEBUG_MODE  0

#if DEBUG_MODE
  #define DBG_BEGIN(x)    Serial.begin(x)
  #define DBG_PRINT(x)    Serial.print(x)
  #define DBG_PRINTLN(x)  Serial.println(x)
#else
  #define DBG_BEGIN(x)
  #define DBG_PRINT(x)
  #define DBG_PRINTLN(x)
#endif

SoftwareSerial gpsSerial(GPS_RX_PIN, GPS_TX_PIN);
TinyGPSPlus gps;

// ---------------------------------------------------------------
// Medida y cola circular
// ---------------------------------------------------------------
struct Fix {
  uint32_t ts;      // epoch UTC (segundos) segun los satelites
  double   lat;
  double   lng;
  uint8_t  sats;
  float    hdop;
};

Fix      pending[MAX_PENDING];
uint16_t pHead  = 0;   // indice de la medida mas antigua
uint16_t pCount = 0;   // cuantas hay guardadas

void queuePush(const Fix &f) {
  if (pCount == MAX_PENDING) {          // cola llena: descarta la mas antigua
    pHead = (pHead + 1) % MAX_PENDING;
    pCount--;
  }
  pending[(pHead + pCount) % MAX_PENDING] = f;
  pCount++;
}

void queuePop() {
  pHead = (pHead + 1) % MAX_PENDING;
  pCount--;
}

// ---------------------------------------------------------------
// Utilidades
// ---------------------------------------------------------------

// Fecha/hora UTC -> epoch Unix (segundos desde 1970-01-01)
uint32_t toUnix(uint16_t y, uint8_t m, uint8_t d, uint8_t hh, uint8_t mm, uint8_t ss) {
  int32_t  yy  = (int32_t)y - (m <= 2 ? 1 : 0);
  int32_t  era = yy / 400;
  uint32_t yoe = (uint32_t)(yy - era * 400);
  uint32_t doy = (153UL * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  uint32_t doe = yoe * 365UL + yoe / 4 - yoe / 100 + doy;
  int32_t  days = era * 146097L + (int32_t)doe - 719468L;
  return (uint32_t)days * 86400UL + hh * 3600UL + mm * 60UL + ss;
}

String buildPayload(const Fix &f) {
  return String(DEVICE_ID) + ","
       + String(f.ts) + ","
       + String(f.lat, 6) + ","
       + String(f.lng, 6) + ","
       + String(f.sats) + ","
       + String(f.hdop, 1);
}

// ---------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------
void setup() {
  #ifdef LED_BUILTIN
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
  #endif
  #ifdef LED_RED
    pinMode(LED_RED, OUTPUT);
    digitalWrite(LED_RED, LOW);
  #endif
  #ifdef LED_BLUE
    pinMode(LED_BLUE, OUTPUT);
    digitalWrite(LED_BLUE, LOW);
  #endif
  #ifdef LED_CONN
    pinMode(LED_CONN, OUTPUT);
    digitalWrite(LED_CONN, LOW);
  #endif

  #ifdef GPS_POWER_PIN
    pinMode(GPS_POWER_PIN, OUTPUT);
    digitalWrite(GPS_POWER_PIN, GPS_POWER_OFF);
  #endif

  DBG_BEGIN(115200);
#if DEBUG_MODE
  while (!Serial && millis() < 3000);
#endif

  SPI.setPins(LORA_MISO, LORA_SCK, LORA_MOSI);
  SPI.begin();
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQUENCY)) {
    DBG_PRINTLN("Error: no se pudo iniciar el modulo LoRa.");
    while (1) { delay(1000); }
  }

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setTxPower(17);
  LoRa.enableCrc();        // el receptor descarta paquetes corruptos
  LoRa.sleep();

  DBG_PRINTLN("Nodo GPS listo.");
}

void loop() {
  Fix nueva;
  bool fixValido = obtenerPosicionGPS(nueva);

  if (fixValido) {
    if (enviarConAck(nueva)) {
      // Enlace OK: aprovecha para vaciar las pendientes
      enviarPendientes();
    } else {
      queuePush(nueva);
      DBG_PRINT("Sin ACK, medida guardada. Pendientes: ");
      DBG_PRINTLN(pCount);
    }
  } else if (pCount > 0) {
    // Sin fix, pero se intenta entregar lo que ya estaba guardado
    enviarPendientes();
  }

  // Reintenta mas seguido mientras no haya fix; vuelve al intervalo normal al obtenerlo.
  delay(fixValido ? TX_INTERVAL_MS : GPS_RETRY_INTERVAL_MS);
}

// ---------------------------------------------------------------
// GPS
// ---------------------------------------------------------------
bool obtenerPosicionGPS(Fix &f) {
  #ifdef GPS_POWER_PIN
    digitalWrite(GPS_POWER_PIN, GPS_POWER_ON);
    delay(100);  // tiempo de arranque del modulo
  #endif

  gpsSerial.begin(GPS_BAUD);

  unsigned long start = millis();
  bool fixValido = false;

  while (millis() - start < GPS_FIX_TIMEOUT_MS) {
    while (gpsSerial.available()) {
      gps.encode(gpsSerial.read());
    }
    // Posicion nueva y valida, con fecha y hora recien actualizadas
    // (age < 2 s evita usar una fecha vieja del ciclo anterior)
    if (gps.location.isUpdated() && gps.location.isValid() &&
        gps.date.isValid() && gps.time.isValid() &&
        gps.date.age() < 2000 && gps.time.age() < 2000 &&
        gps.date.year() >= 2024) {
      fixValido = true;
      break;
    }
  }

  if (fixValido) {
    f.ts   = toUnix(gps.date.year(), gps.date.month(), gps.date.day(),
                    gps.time.hour(), gps.time.minute(), gps.time.second());
    f.lat  = gps.location.lat();
    f.lng  = gps.location.lng();
    f.sats = gps.satellites.value();
    f.hdop = gps.hdop.hdop();
    DBG_PRINT("Fix obtenido: ");
    DBG_PRINTLN(buildPayload(f));
  } else {
    DBG_PRINTLN("Timeout esperando fix GPS.");
  }

  gpsSerial.end();
  #ifdef GPS_POWER_PIN
    digitalWrite(GPS_POWER_PIN, GPS_POWER_OFF);
  #endif

  return fixValido;
}

// ---------------------------------------------------------------
// LoRa con confirmacion
// ---------------------------------------------------------------

// Envia la medida y espera el ACK. Devuelve true si fue confirmada.
bool enviarConAck(const Fix &f) {
  String payload     = buildPayload(f);
  String expectedAck = String("ACK,") + DEVICE_ID + "," + String(f.ts);

  for (uint8_t intento = 0; intento < MAX_TRIES; intento++) {
    LoRa.idle();

    DBG_PRINT("Transmitiendo: ");
    DBG_PRINTLN(payload);

    LoRa.beginPacket();
    LoRa.print(payload);
    LoRa.endPacket();          // bloqueante hasta terminar de transmitir

    LoRa.receive();            // pasa a escuchar el ACK
    unsigned long t0 = millis();
    while (millis() - t0 < ACK_TIMEOUT_MS) {
      int size = LoRa.parsePacket();
      if (size) {
        String resp = "";
        while (LoRa.available()) resp += (char)LoRa.read();
        if (resp == expectedAck) {
          DBG_PRINTLN("ACK recibido");
          LoRa.sleep();
          return true;
        }
        // cualquier otro paquete se ignora y se sigue esperando
      }
    }

    DBG_PRINTLN("Sin ACK, reintentando...");
    delay(random(100, 400));   // pequeno desfase aleatorio entre reintentos
  }

  LoRa.sleep();
  return false;
}

// Envia las medidas guardadas, de la mas antigua a la mas nueva.
// Se detiene en la primera que no sea confirmada.
void enviarPendientes() {
  while (pCount > 0) {
    if (enviarConAck(pending[pHead])) {
      queuePop();
    } else {
      DBG_PRINT("Pendientes sin entregar: ");
      DBG_PRINTLN(pCount);
      return;
    }
  }
  DBG_PRINTLN("Cola de pendientes vacia.");
}
