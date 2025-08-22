/* ============================================================================
 *  ANCHOR — FAST mode (SHORTDATA FAST), always-on listener
 *  Pins (Cerdas): EN_UWB=5, SCK=14, MISO=16, MOSI=18, SS=33, RST=7, IRQ=13
 *  Mode & NET sama dengan TAG
 * ============================================================================ */

#include <Arduino.h>
#include <SPI.h>
#include "DW1000.h"
#include "DW1000Ranging.h"

// ---------- Pins ----------
#define EN_UWB    5
#define SPI_SCK  14
#define SPI_MISO 16
#define SPI_MOSI 18
#define PIN_SS   33
const uint8_t PIN_RST = 7;
const uint8_t PIN_IRQ = 13;

// ---------- KONFIG ANCHOR (UBAH 3 BARIS) ----------
const char*   ANCH_ID      = "A1";
const uint16_t SHORT_ADDR  = 0xB101;                        // unik per anchor
char          ANCH_ADDR[]  = "AA:00:22:EA:82:60:3B:01";     // EUI64 anchor
// --------------------------------------------------

const uint16_t NETWORK_ID = 0xDECA;
const uint8_t* MODE_FAST  = DW1000.MODE_SHORTDATA_FAST_ACCURACY; // samakan dengan TAG
const uint32_t WARMUP_MS  = 30;

// ---------- Callbacks (opsional untuk debug) ----------
void cbNewRange() {
  DW1000Device* dev = DW1000Ranging.getDistantDevice();
  if (!dev) return;
  Serial.printf("[ANCH-%s] SA:0x%04X  Range: %.2f m\n",
                ANCH_ID, dev->getShortAddress(), dev->getRange());
}
void cbNewDev(DW1000Device* d) {
  Serial.printf("[ANCH-%s] New device SA:0x%04X\n", ANCH_ID, d->getShortAddress());
}
void cbInactive(DW1000Device* d) {
  Serial.printf("[ANCH-%s] Inactive SA:0x%04X\n", ANCH_ID, d->getShortAddress());
}

void uwb_on() {
  pinMode(EN_UWB, OUTPUT);
  digitalWrite(EN_UWB, HIGH);
  delay(WARMUP_MS);

  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);

  DW1000Ranging.attachNewRange(cbNewRange);
  DW1000Ranging.attachNewDevice(cbNewDev);
  DW1000Ranging.attachInactiveDevice(cbInactive);

  // Short address unik + NET + MODE FAST
  DW1000Ranging.configureNetwork(SHORT_ADDR, NETWORK_ID, MODE_FAST);
  DW1000Ranging.startAsAnchor(ANCH_ADDR, MODE_FAST, false);

  Serial.printf("[ANCH-%s] ON, NET=0x%04X, SA=0x%04X, EUI=%s (FAST)\n",
                ANCH_ID, NETWORK_ID, SHORT_ADDR, ANCH_ADDR);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  uwb_on();
}

void loop() {
  DW1000Ranging.loop();
  yield();
}
