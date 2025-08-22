/* ============================================================================
 *  TAG — TDMA stream (FAST), target anchor spesifik via requestRangingToShort()
 *  Wi-Fi: SSID=saung, PASS=Asiap123
 *  Pins (Cerdas): EN_UWB=5, SCK=14, MISO=16, MOSI=18, SS=33, RST=7, IRQ=13
 *
 *  SYNC dari PC (unicast 4311 & 4210):
 *    "TDMA:START=<epoch_ms>;SLOT=<ms>;ORDER=TAG1,TAG2,..."
 *  OUT ke PC (bcast 4211):
 *    "RANGE:<TAG_ID>,<meter|NAN>,AIDX=<0..>,ASHORT=0xXXXX,TARGET=0xXXXX,F=<frame>"
 * ============================================================================ */

#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "DW1000.h"
#include "DW1000Ranging.h"

// ---------- Wi-Fi ----------
const char* WIFI_SSID = "saung";
const char* WIFI_PASS = "Asiap123";
WiFiUDP udpTdma, udpCmd, udpTx;
const uint16_t PORT_TDMA  = 4311;   // SYNC utama
const uint16_t PORT_GET   = 4210;   // SYNC fallback (jalur lama GET)
const uint16_t PORT_RANGE = 4211;   // kirim hasil ke PC
IPAddress BCAST(255,255,255,255);

// ---------- Pins (Cerdas) ----------
#define EN_UWB    5
#define SPI_SCK  14
#define SPI_MISO 16
#define SPI_MOSI 18
#define PIN_SS   33
const uint8_t PIN_RST = 7;
const uint8_t PIN_IRQ = 13;

// ---------- KONFIG TAG (UBAH INI) ----------
const char*   TAG_ID      = "TAG1";                 // "TAG1"/"TAG2"/...
const uint16_t SHORT_ADDR = 0xA101;                // unik per TAG
char          TAG_ADDR[]  = "7D:00:22:EA:82:60:3B:9C"; // EUI64 board
const uint16_t NETWORK_ID = 0xDECA;

// ---------- DAFTAR ANCHOR (UBAH INI) ----------
struct AnchorCfg { uint16_t shortAddr; const char* eui; };
const AnchorCfg ANCHORS[] = {
  { 0xA101, "1D:00:22:EA:82:60:AA:01" }, // A1
  { 0xA202, "2D:00:22:EA:82:60:AA:02" }, // A2
  { 0xA303, "3D:00:22:EA:82:60:AA:03" }, // A3
};
const uint8_t NUM_ANCHORS = sizeof(ANCHORS)/sizeof(ANCHORS[0]);

// ---------- MODE UWB ----------
const uint8_t* MODE_FAST = DW1000.MODE_SHORTDATA_FAST_ACCURACY;


// ---------- Tuning ----------
#define MAX_ATTEMPTS            2          // 1 cepat; 2 lebih andal (pastikan muat slot)
const uint32_t SHOT_TIMEOUT_MS  = 1100;    // timeout per attempt
const uint32_t WARMUP_MS        = 60;      // radio warmup
const uint32_t TDMA_GUARD_MS    = 120;     // guard di ujung slot

// ---------- State UWB ----------
volatile bool gotRange=false;
bool   shotActive=false;
float  lastMeters=NAN;
uint16_t lastAnchorShort=0;    // anchor yg benar-benar menjawab
uint16_t targetAnchorShort=0;  // anchor yang kita target
int8_t  lastAnchorIdx=-1;
uint32_t shotDeadline=0;
uint8_t  attempt=0;

// ---------- State TDMA ----------
bool tdmaActive=false;
int  myIndex=-1, orderCount=0;
uint32_t slotMs=0;
int64_t masterStartMs=0;
double  clkOffsetMs=0.0;
uint64_t lastShotFrame=(uint64_t)-1;
bool firstAfterSync=false;

// ---------- Util ----------
static inline double masterNowMs(){ return (double)millis() + clkOffsetMs; }
uint64_t currentFrameIdx(){
  if(!tdmaActive||slotMs==0||orderCount==0) return 0;
  double nowM=masterNowMs(); if(nowM<(double)masterStartMs) return 0;
  double sf=(double)slotMs*(double)orderCount;
  return (uint64_t)((nowM-(double)masterStartMs)/sf);
}
bool isMySlotNow(){
  if(!tdmaActive||myIndex<0||slotMs==0||orderCount==0) return false;
  double nowM=masterNowMs(); if(nowM<(double)masterStartMs) return false;
  double sf=(double)slotMs*(double)orderCount;
  double pos=fmod(nowM-(double)masterStartMs+1e-6, sf);
  uint32_t idx=(uint32_t)(pos/slotMs);
  uint32_t within=(uint32_t)pos%slotMs;
  if((int)idx!=myIndex) return false;
  if(within>(slotMs-TDMA_GUARD_MS)) return false;
  return true;
}
int8_t idxForShort(uint16_t s){
  for(uint8_t i=0;i<NUM_ANCHORS;i++) if(ANCHORS[i].shortAddr==s) return (int8_t)i;
  return -1;
}

// ---------- TX gate: batasi TX internal ke slot saya ----------
bool txGate(){
  if(!tdmaActive) return true;   // sebelum SYNC: izinkan agar discovery jalan
  return isMySlotNow();          // hanya TX ketika slot saya
}

// ---------- Callbacks ----------
void cbNewRange(){
  DW1000Device* dev = DW1000Ranging.getDistantDevice();
  if(!dev) return;
  lastMeters       = dev->getRange();
  lastAnchorShort  = dev->getShortAddress();
  lastAnchorIdx    = idxForShort(lastAnchorShort);
  gotRange         = true;
}
void cbNewDev(DW1000Device*) {}
void cbInactive(DW1000Device*) {}

// ---------- UWB helpers ----------
void uwb_on(){
  digitalWrite(EN_UWB,HIGH);
  delay(WARMUP_MS);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);
  DW1000Ranging.attachNewRange(cbNewRange);
  DW1000Ranging.attachNewDevice(cbNewDev);
  DW1000Ranging.attachInactiveDevice(cbInactive);
  DW1000Ranging.configureNetwork(SHORT_ADDR, NETWORK_ID, MODE_FAST);
  DW1000Ranging.setTxGate(txGate);                 // penting
  DW1000Ranging.startAsTag(TAG_ADDR, MODE_FAST, false);
  delay(6);
}
void uwb_off(){
  DW1000.softReset();
  DW1000.deepSleep();
  digitalWrite(EN_UWB,LOW);
}

void sendRange(float m){
  if(!isnan(m) && (m<0.0f||m>50.0f)) m=NAN;       // clamp nilai absurd
  char buf[140];
  uint64_t f = currentFrameIdx();
  uint8_t aidx = (NUM_ANCHORS==0)?0:(uint8_t)(f % NUM_ANCHORS); // anchor target frame ini
  int n = isnan(m)
    ? snprintf(buf,sizeof(buf),
               "RANGE:%s,NAN,AIDX=%u,ASHORT=0x0000,TARGET=0x%04X,F=%llu\n",
               TAG_ID,aidx,(unsigned)targetAnchorShort,(unsigned long long)f)
    : snprintf(buf,sizeof(buf),
               "RANGE:%s,%.2f,AIDX=%u,ASHORT=0x%04X,TARGET=0x%04X,F=%llu\n",
               TAG_ID,m,aidx,(unsigned)lastAnchorShort,(unsigned)targetAnchorShort,
               (unsigned long long)f);
  udpTx.beginPacket(BCAST, PORT_RANGE);
  udpTx.write((const uint8_t*)buf, n);
  udpTx.endPacket();
  Serial.printf("[TAG-%s] %s", TAG_ID, buf);
}

void startShotTarget(uint16_t sa){
  gotRange=false; lastMeters=NAN; lastAnchorShort=0; lastAnchorIdx=-1;
  targetAnchorShort = sa;
  uwb_on();
  attempt = 0;

  // attempt #1
  (void)DW1000Ranging.requestRangingToShort(targetAnchorShort);
  shotDeadline = millis() + SHOT_TIMEOUT_MS;
  shotActive   = true;
}

// ---------- TDMA SYNC ----------
void handleTdmaSync(const char* s){
  // TDMA:START=...,SLOT=...,ORDER=TAG1,TAG2,...
  int64_t mst=0; uint32_t sm=0;
  const char* pS=strstr(s,"START=");
  const char* pL=strstr(s,"SLOT=");
  const char* pO=strstr(s,"ORDER=");
  if(!pS||!pL||!pO) return;

  sscanf(pS,"START=%lld",&mst);
  sscanf(pL,"SLOT=%u",&sm);
  char order[96]={0}; sscanf(pO,"ORDER=%95[^\r\n]",order);

  int idx=-1,cnt=0;
  for(char* tok=strtok(order,","); tok; tok=strtok(NULL,",")){
    if(strcmp(tok,TAG_ID)==0) idx=cnt;
    cnt++;
  }
  if(idx<0) return;

  masterStartMs=mst; slotMs=sm; orderCount=cnt; myIndex=idx;
  double newOff=(double)masterStartMs-(double)millis();
  clkOffsetMs=0.9*clkOffsetMs+0.1*newOff;
  tdmaActive=true; firstAfterSync=true;

  Serial.printf("[TAG-%s] SYNC ok: START=%lld SLOT=%u idx=%d/%d\n",
                TAG_ID,(long long)masterStartMs,slotMs,myIndex,orderCount);
}

// ---------- Arduino ----------
void setup(){
  pinMode(EN_UWB,OUTPUT); digitalWrite(EN_UWB,LOW);
  Serial.begin(115200); delay(200);

  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID,WIFI_PASS);
  while(WiFi.status()!=WL_CONNECTED){ delay(200); }
  Serial.print("[TAG] IP: "); Serial.println(WiFi.localIP());

  udpTdma.begin(PORT_TDMA);
  udpCmd.begin(PORT_GET);   // fallback SYNC
  udpTx.begin(0);
  Serial.printf("[TAG-%s] TDMA ready. Listen %u & %u, send %u (bcast)\n",
                TAG_ID,PORT_TDMA,PORT_GET,PORT_RANGE);
}

void loop(){
  // --- SYNC via 4311
  int n=udpTdma.parsePacket();
  if(n>0){
    char b[160]={0}; int r=udpTdma.read(b,sizeof(b)-1); b[r]=0;
    if(strstr(b,"TDMA:")){
      Serial.printf("[TAG-%s] SYNC pkt 4311 from %s\n",
        TAG_ID,udpTdma.remoteIP().toString().c_str());
      handleTdmaSync(b);
    }
  }
  // --- SYNC via 4210 (fallback)
  n=udpCmd.parsePacket();
  if(n>0){
    char b[160]={0}; int r=udpCmd.read(b,sizeof(b)-1); b[r]=0;
    if(strstr(b,"TDMA:")){
      Serial.printf("[TAG-%s] SYNC pkt 4210 from %s\n",
        TAG_ID,udpCmd.remoteIP().toString().c_str());
      handleTdmaSync(b);
    }
  }

  // --- Trigger 1x shot per frame saat slot saya, target anchor rotasi ---
  if(tdmaActive){
    uint64_t f=currentFrameIdx();
    if((isMySlotNow() || firstAfterSync) && !shotActive && f!=lastShotFrame){
      firstAfterSync=false;
      lastShotFrame=f;
      if(NUM_ANCHORS==0){ /* nothing */ }
      else {
        uint8_t aidx = (uint8_t)(f % NUM_ANCHORS);           // A1->A2->A3...
        startShotTarget( ANCHORS[aidx].shortAddr );
      }
    }
  }

  // --- Jalankan shot (dengan 1 retry dalam slot jika perlu) ---
  if(shotActive){
    DW1000Ranging.loop(); yield();

    if(gotRange){
      gotRange=false; sendRange(lastMeters);
      uwb_off(); shotActive=false;

    } else if((int32_t)(millis()-shotDeadline) > 0){
      if(attempt+1 < MAX_ATTEMPTS && isMySlotNow()){
        attempt++;
        // retry cepat ke anchor target yang sama
        (void)DW1000Ranging.requestRangingToShort(targetAnchorShort);
        shotDeadline = millis() + SHOT_TIMEOUT_MS;
      } else {
        sendRange(NAN);
        uwb_off(); shotActive=false;
      }
    }
  }
}
