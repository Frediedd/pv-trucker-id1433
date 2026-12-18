// =====================================================================
//  TRACKER PV ID-1433 -- STEROWNIK AZYMUTU (os pionowa)
//  Seeeduino Nano + DRV8825 + 17HD40005-22B + DS3231 (UTC) + 2 fotorezystory
//  Tryb hybrydowy: algorytm astronomiczny + korekta optyczna przy sloncu.
//
//  KOMENDY SERWISOWE (Monitor portu szeregowego, 9600, "Nowa linia"):
//    p      - status: czas RTC, pozycja slonca, pozycja panelu, fotorezystory
//    a180   - "panel stoi teraz na 180 st." (ustawia pozycje BEZ ruchu)
//    g200   - obroc platforme na azymut 200 st. (wlacza tryb reczny)
//    m      - tryb reczny (wstrzymuje sledzenie)
//    r      - powrot do sledzenia automatycznego
//    l      - podglad fotorezystorow co 0,5 s (dowolna komenda konczy)
//    s      - STOP (przerywa ruch, wlacza tryb reczny)
// =====================================================================
#include <Wire.h>
#include <RTClib.h>
#include <EEPROM.h>

// ---------------- PINY ----------------
const int STEP_PIN = 2;
const int DIR_PIN  = 3;
const int EN_PIN   = 4;
const int LDR_E    = A0;
const int LDR_W    = A1;

const float LAT = 54.40;
const float LON = 18.60;
const float GEAR      = 67.0 / 31.0;
const int   MICROSTEP = 1;
const float DEG_PER_STEP = 360.0 / (200.0 * MICROSTEP * GEAR);
const int   STEP_US   = 800;
const float AZ_MIN  = 40.0;
const float AZ_MAX  = 320.0;
const float AZ_PARK = 90.0;
const bool  USE_OPTICAL   = true;
const int   SUN_THRESHOLD = 600;
const int   DEADBAND      = 30;
const float OPT_STEP_DEG  = 1.0;
const float OPT_MAX_DEV   = 15.0;
const unsigned long PERIOD_MS = 10000;
const unsigned long SAVE_MS   = 15UL * 60000UL;

RTC_DS3231 rtc;
float currentAz = AZ_PARK;
bool  manualMode = false;
bool  liveLDR = false;
bool  parked = false;
unsigned long lastTrack = 0, lastSave = 0, lastLive = 0;

struct Slot { uint32_t seq; float az; };
const int NSLOTS = 1024 / sizeof(Slot);
int slotIdx = NSLOTS - 1;
uint32_t seqNow = 0;

void loadPosition() {
  Slot s; bool found = false;
  for (int i = 0; i < NSLOTS; i++) {
    EEPROM.get(i * sizeof(Slot), s);
    if (s.seq != 0xFFFFFFFFUL && s.az >= AZ_MIN && s.az <= AZ_MAX &&
        (!found || s.seq > seqNow)) {
      seqNow = s.seq; slotIdx = i; currentAz = s.az; found = true;
    }
  }
  if (!found) { currentAz = AZ_PARK; seqNow = 0; slotIdx = NSLOTS - 1; }
}

void savePosition() {
  slotIdx = (slotIdx + 1) % NSLOTS;
  Slot s = { ++seqNow, currentAz };
  EEPROM.put(slotIdx * sizeof(Slot), s);
  lastSave = millis();
}

int dayOfYear(int y, int m, int d) {
  const int cum[] = {0,31,59,90,120,151,181,212,243,273,304,334};
  int n = cum[m - 1] + d;
  bool leap = (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
  if (leap && m > 2) n++;
  return n;
}

void sunPosition(DateTime t, float &az, float &el) {
  int doy = dayOfYear(t.year(), t.month(), t.day());
  float hour = t.hour() + t.minute() / 60.0 + t.second() / 3600.0;
  float g = 2.0 * PI / 365.0 * (doy - 1 + (hour - 12.0) / 24.0);

  float eqt = 229.18 * (0.000075 + 0.001868 * cos(g) - 0.032077 * sin(g)
              - 0.014615 * cos(2 * g) - 0.040849 * sin(2 * g));
  float decl = 0.006918 - 0.399912 * cos(g) + 0.070257 * sin(g)
              - 0.006758 * cos(2 * g) + 0.000907 * sin(2 * g)
              - 0.002697 * cos(3 * g) + 0.00148 * sin(3 * g);

  float tst = hour * 60.0 + eqt + 4.0 * LON;
  float ha  = radians(tst / 4.0 - 180.0);
  float lat = radians(LAT);

  float sinEl = sin(lat) * sin(decl) + cos(lat) * cos(decl) * cos(ha);
  el = degrees(asin(sinEl));
  az = degrees(atan2(sin(ha), cos(ha) * sin(lat) - tan(decl) * cos(lat))) + 180.0;
}

int readLDR(int pin) {
  long s = 0;
  for (int i = 0; i < 16; i++) s += analogRead(pin);
  return s / 16;
}

bool moveToAzimuth(float target) {
  target = constrain(target, AZ_MIN, AZ_MAX);
  long steps = lround((target - currentAz) / DEG_PER_STEP);
  if (steps == 0) return true;

  digitalWrite(EN_PIN, LOW);
  digitalWrite(DIR_PIN, steps > 0 ? HIGH : LOW);
  int dir = steps > 0 ? 1 : -1;
  bool ok = true;

  for (long i = 0; i < labs(steps); i++) {
    if ((i & 63) == 0 && Serial.available() && Serial.peek() == 's') {
      Serial.read();
      ok = false;
      break;
    }
    digitalWrite(STEP_PIN, HIGH); delayMicroseconds(STEP_US);
    digitalWrite(STEP_PIN, LOW);  delayMicroseconds(STEP_US);
    currentAz += dir * DEG_PER_STEP;
  }
  digitalWrite(EN_PIN, HIGH); 
  if (!ok) {
    manualMode = true;
    Serial.print("STOP. Panel az = "); Serial.print(currentAz, 1);
    Serial.println(" (tryb reczny, 'r' = powrot do sledzenia)");
    savePosition();
  }
  return ok;
}

void printStatus() {
  DateTime t = rtc.now();
  float az, el;
  sunPosition(t, az, el);
  char buf[24];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());
  Serial.print("RTC (UTC): "); Serial.println(buf);
  Serial.print("Slonce:  az = "); Serial.print(az, 1);
  Serial.print("  el = "); Serial.println(el, 1);
  Serial.print("Panel:   az = "); Serial.println(currentAz, 1);
  Serial.print("LDR E/W: "); Serial.print(readLDR(LDR_E));
  Serial.print(" / "); Serial.println(readLDR(LDR_W));
  Serial.print("Tryb:    "); Serial.println(manualMode ? "RECZNY" : "AUTO");
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = cmd.charAt(0);
  float val = cmd.substring(1).toFloat();
  bool hasVal = cmd.length() > 1;

  if (liveLDR) { liveLDR = false; Serial.println("Koniec podgladu."); if (c == 'l') return; }

  switch (c) {
    case 'p': printStatus(); break;
    case 'a':
      if (hasVal && val >= AZ_MIN && val <= AZ_MAX) {
        currentAz = val; savePosition();
        Serial.print("Pozycja ustawiona na "); Serial.println(currentAz, 1);
      } else Serial.println("Uzycie: a180 (zakres 40-320)");
      break;
    case 'g':
      if (hasVal) {
        manualMode = true;
        Serial.print("Obrot na "); Serial.println(val, 1);
        if (moveToAzimuth(val)) { savePosition(); Serial.print("Panel az = "); Serial.println(currentAz, 1); }
      } else Serial.println("Uzycie: g200");
      break;
    case 'm': manualMode = true;  Serial.println("Tryb RECZNY"); break;
    case 'r': manualMode = false; lastTrack = 0; Serial.println("Tryb AUTO"); break;
    case 'l': liveLDR = true; Serial.println("Podglad LDR (dowolna komenda konczy)"); break;
    case 's': manualMode = true; Serial.println("STOP, tryb RECZNY"); break;
    default:  Serial.println("Komendy: p, a<kat>, g<kat>, m, r, l, s");
  }
}

void trackStep() {
  float az, el;
  sunPosition(rtc.now(), az, el);

  if (el > 0) {
    parked = false;
    float target = az;

    if (USE_OPTICAL) {
      int e = readLDR(LDR_E), w = readLDR(LDR_W);
      
      if (e + w > SUN_THRESHOLD && abs(e - w) > DEADBAND) {
        float corr = currentAz + (e > w ? -OPT_STEP_DEG : OPT_STEP_DEG);
        target = constrain(corr, az - OPT_MAX_DEV, az + OPT_MAX_DEV);
      } else if (e + w > SUN_THRESHOLD) {
        target = currentAz;
      }
    }
    moveToAzimuth(target);
  } else if (!parked) {
    if (moveToAzimuth(AZ_PARK)) {
      parked = true;
      savePosition();
      Serial.println("Noc, zaparkowano");
    }
  }
}

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);
  Serial.begin(9600);
  Serial.setTimeout(50);

  if (!rtc.begin()) { Serial.println("Brak RTC!"); while (1); }

  loadPosition();
  Serial.print("Start, azymut panelu = "); Serial.println(currentAz, 1);
  Serial.println("Komendy: p, a<kat>, g<kat>, m, r, l, s");
}

void loop() {
  if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));

  unsigned long now = millis();

  if (liveLDR && now - lastLive >= 500) {
    lastLive = now;
    int e = readLDR(LDR_E), w = readLDR(LDR_W);
    Serial.print("E="); Serial.print(e); Serial.print(" W="); Serial.print(w);
    Serial.print(" suma="); Serial.print(e + w);
    Serial.print(" roznica="); Serial.println(e - w);
  }

  if (!manualMode && (lastTrack == 0 || now - lastTrack >= PERIOD_MS)) {
    lastTrack = now;
    trackStep();
  }

  if (now - lastSave >= SAVE_MS) savePosition();
}