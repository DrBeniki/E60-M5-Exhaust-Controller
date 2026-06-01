// E60 M5 Exhaust Controller v1.6 (Cory Fowler's MCP_CAN_lib)
// Debug/Logging Modes:
//   DEBUG 0 = no serial output
//   DEBUG 1 = human-readable debug
//   DEBUG 2 = CSV logging (easy to import to Excel/Matlab)

#include <SPI.h>
#include <mcp_can.h>

// ===== Debug mode toggle =====
#define DEBUG 1   // 0=off, 1=human-readable, 2=CSV logging

const int RELAY_PIN     = 3;
const int RELAY_OPEN    = LOW;  // flip if wiring inverted
const int RELAY_CLOSED  = HIGH;

volatile int RPM        = 0;
volatile int Throttle   = 0;  // %
volatile int M_Mode     = 1;  // 0=OFF, 1=ON
volatile int EDC_Mode   = 2;  // 1=Comfort, 2=Normal, 3=Sport

int lastValveState      = 1;  // default OPEN (safety)
unsigned long lastCAN   = 0;
const unsigned long CAN_TIMEOUT_MS = 500;
const unsigned long STARTUP_HOLD_OPEN_MS = 2000;

MCP_CAN CAN(10);  // CS pin

// ===== Axes =====
const int rpmBreaks[] = {0, 1300, 3000, 4000, 6000, 9000};
const int thrBreaks[] = {0, 5, 25, 75, 100};

const int rpmSize = sizeof(rpmBreaks)/sizeof(rpmBreaks[0]);
const int thrSize = sizeof(thrBreaks)/sizeof(thrBreaks[0]);

// =========================
// Valve tables (Throttle rows x RPM cols)
// 0=Closed, 1=Open, 2=Hold (hysteresis)
// Tweak these to taste; they’re placeholders illustrating strategy
// =========================

// M-Mode ON  
uint8_t table_MModeOn[thrSize][rpmSize] = { 
/* Thr \ RPM: 0    1300    3000    4000    6000    9000*/  
/* 0% */  {1,    1,    1,    1,    1,    1},
/* 5% */  {1,    1,    1,    1,    1,    1},
/* 25% */ {1,    1,    1,    1,    1,    1},
/* 75% */ {1,    1,    1,    1,    1,    1},
/* 100% */  {1,    1,    1,    1,    1,    1},
};  
  
// M-Mode OFF + Comfort 
uint8_t table_Comfort[thrSize][rpmSize] = { 
/* Thr \ RPM: 0    1300    3000    4000    6000    9000*/  
/* 0% */  {0,    0,    2,    2,    1,    1},
/* 5% */  {0,    0,    2,    2,    1,    1},
/* 25% */ {0,    0,    2,    1,    1,    1},
/* 75% */ {0,    0,    2,    1,    1,    1},
/* 100% */  {0,    0,    1,    1,    1,    1}
};  

  
// M-Mode OFF + Normal  
uint8_t table_Normal[thrSize][rpmSize] = {  
/* Thr \ RPM: 0    1300    3000    4000    6000    9000*/  
/* 0% */  {1,    1,    2,    2,    1,    1},
/* 5% */  {0,    0,    2,    2,    1,    1},
/* 25% */ {0,    0,    2,    1,    1,    1},
/* 75% */ {0,    0,    1,    1,    1,    1},
/* 100% */  {0,    0,    1,    1,    1,    1}
};  
  
// M-Mode OFF + Sport 
uint8_t table_Sport[thrSize][rpmSize] = { 
/* Thr \ RPM: 0    1300    3000    4000    6000    9000*/  
/* 0% */  {1,    1,    1,    1,    1,    1},
/* 5% */  {1,    0,    1,    1,    1,    1},
/* 25% */ {1,    0,    1,    1,    1,    1},
/* 75% */ {1,    0,    1,    1,    1,    1},
/* 100% */  {1,    0,    1,    1,    1,    1}
};  


void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OPEN);
  delay(STARTUP_HOLD_OPEN_MS);

#if DEBUG > 0
  Serial.begin(115200);
  if (DEBUG == 1) {
    Serial.println("Exhaust Controller v1.6 starting... (Human-readable debug)");
  } else if (DEBUG == 2) {
    Serial.println("RPM,Throttle,M_Mode,EDC_Mode,Valve"); // CSV header
  }
#endif

  if (CAN.begin(MCP_ANY, CAN_100KBPS, MCP_8MHZ) == CAN_OK) {
#if DEBUG == 1
    Serial.println("MCP2515 Initialized Successfully");
#endif
  } else {
#if DEBUG == 1
    Serial.println("Error Initializing MCP2515");
#endif
    while (1);
  }
  CAN.setMode(MCP_NORMAL);

  lastCAN = millis();
}

void loop() {
  const unsigned long now = millis();

  // CAN watchdog
  if (now - lastCAN > CAN_TIMEOUT_MS) {
    forceExhaustOpen();
    CAN.begin(MCP_ANY, CAN_100KBPS, MCP_8MHZ);
    CAN.setMode(MCP_NORMAL);
    lastCAN = now;
#if DEBUG == 1
    Serial.println("CAN timeout - forcing exhaust OPEN");
#endif
  }

  // Read CAN
  long unsigned int rxId;
  byte len = 0;
  byte buf[8];

  if (CAN.checkReceive() == CAN_MSGAVAIL) {
    CAN.readMsgBuf(&rxId, &len, buf);
    lastCAN = now;

    if (rxId == 0x0AA) {
      RPM      = (buf[5] * 256 + buf[4]) / 4;
      Throttle = (int)(buf[3] / 2.55);
      if (Throttle < 0) Throttle = 0;
      if (Throttle > 100) Throttle = 100;
      if (RPM < 0) RPM = 0;
    }

    if (rxId == 0x399) {
      M_Mode = (buf[4] > 200) ? 1 : 0;
    }

    if (rxId == 0x315) {
      EDC_Mode = 1;
      if (buf[1] == 241) EDC_Mode = 1; // Comfort
      if (buf[1] == 242) EDC_Mode = 2; // Normal
      if (buf[1] == 250) EDC_Mode = 3; // Sport
    }
  }

  // Lookup state
  const uint8_t state = lookupValveState();

  if (state == 0) setExhaustClosed();
  else if (state == 1) setExhaustOpen();
  else applyValveState(lastValveState);

#if DEBUG > 0
  static unsigned long lastPrint = 0;
  if (now - lastPrint > 200) { // print every 200ms
    if (DEBUG == 1) {
      // Human-readable
      Serial.print("RPM: "); Serial.print(RPM);
      Serial.print(" | Thr: "); Serial.print(Throttle);
      Serial.print(" | M: "); Serial.print(M_Mode);
      Serial.print(" | EDC: "); Serial.print(EDC_Mode);
      Serial.print(" | Valve: ");
      if (state == 0) Serial.println("Closed");
      else if (state == 1) Serial.println("Open");
      else Serial.println("Hold");
    } else if (DEBUG == 2) {
      // CSV logging
      Serial.print(RPM); Serial.print(",");
      Serial.print(Throttle); Serial.print(",");
      Serial.print(M_Mode); Serial.print(",");
      Serial.print(EDC_Mode); Serial.print(",");
      Serial.println(state); // 0/1/2
    }
    lastPrint = now;
  }
#endif
}

// ===== Lookup =====
uint8_t lookupValveState() {
  uint8_t (*table)[rpmSize];
  if (M_Mode == 1) {
    table = table_MModeOn;
  } else {
    if (EDC_Mode == 1)      table = table_Comfort;
    else if (EDC_Mode == 2) table = table_Normal;
    else                    table = table_Sport;
  }

  const int r = getIndex(RPM, rpmBreaks, rpmSize);
  const int t = getIndex(Throttle, thrBreaks, thrSize);
  return table[t][r];
}

int getIndex(int val, const int arr[], int size) {
  int idx = 0;
  while (idx < size - 1 && val >= arr[idx + 1]) idx++;
  return idx;
}

// ===== Valve control =====
void setExhaustOpen() {
  digitalWrite(RELAY_PIN, RELAY_OPEN);
  lastValveState = 1;
}

void setExhaustClosed() {
  digitalWrite(RELAY_PIN, RELAY_CLOSED);
  lastValveState = 0;
}

void forceExhaustOpen() {
  digitalWrite(RELAY_PIN, RELAY_OPEN);
  lastValveState = 1;
}

void applyValveState(int state) {
  if (state == 1) setExhaustOpen();
  else setExhaustClosed();
}
