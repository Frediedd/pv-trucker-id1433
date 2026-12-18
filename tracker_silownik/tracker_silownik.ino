// =====================================================================
//  TRACKER PV ID-1433 -- STEROWNIK ELEWACJI (pochylenie panelu)
//  Seeeduino Nano + BTS7960 + silownik 200 mm / 5 mm/s
//  + DS3231 (UTC) + 2 fotorezystory. Tryb hybrydowy.
//
//  KOMENDY SERWISOWE (Monitor portu szeregowego, 9600, "Nowa linia"):
//    p      - status: czas RTC, pozycja slonca, wysuw, nachylenie, fotorezystory
//    h      - bazowanie (pelne schowanie, pozycja = 0 mm)
//    x120   - przesun silownik na 120 mm (wlacza tryb reczny)
//    t35    - ustaw nachylenie panelu 35 st. wg tabeli kalibracji (tryb reczny)
//    m      - tryb reczny (wstrzymuje sledzenie)
//    r      - powrot do sledzenia automatycznego
//    l      - podglad fotorezystorow co 0,5 s (dowolna komenda konczy)
//    s      - STOP -- dziala ZAWSZE, takze w trakcie ruchu i bazowania
// =====================================================================
#include <Wire.h>
#include <RTClib.h>

// ---------------- PINY ----------------
const int RPWM  = 9;
const int LPWM  = 10;
const int R_EN  = 7;
const int L_EN  = 8;
const int LDR_T = A0;
const int LDR_B = A1;

// ---------------- LOKALIZACJA ----------------
const float LAT = 54.40;
const float LON = 18.60;

const float SPEED_MM_S = 5.0;
const float STROKE_MM  = 200.0;
const unsigned long HOME_MS = 45000;
const float DEAD_MM = 2.0;
const unsigned long REVERSE_PAUSE_MS = 300;

const float calMM[]   = {0, 20, 40, 60, 80, 100, 120, 140, 160, 180, 200};
const float calTilt[] = {85, 78, 70, 62, 54, 46, 38, 30, 22, 14, 8};
const int   NCAL = 11;
const float TILT_PARK = 30.0;  

const bool  USE_OPTICAL    = true;
const int   SUN_THRESHOLD  = 600;
const int   DEADBAND       = 30;
const float OPT_STEP_MM    = 2.0;
const float OPT_MAX_DEV_MM = 20.0;

const unsigned long PERIOD_MS = 10000;

RTC_DS3231 rtc;
enum State { IDLE, MOVING, HOMING };
State state = IDLE;

float posMM = 0;
bool  posKnown = false;
float moveTarget = 0;
int   moveDir = 0;
unsigned long moveStart = 0, moveDuration = 0, lastStop = 0;

int  movesSinceHome = 0;
int  lastDay = -1;
bool manualMode = false;
bool liveLDR = false;
bool parked = false;
unsigned long lastTrack = 0, lastLive = 0;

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

float tiltToMM(float tilt) {
  for (int i = 0; i < NCAL - 1; i++) {
    float a = calTilt[i], b = calTilt[i + 1];
    if ((tilt <= a && tilt >= b) || (tilt >= a && tilt <= b))
      return calMM[i] + (tilt - a) / (b - a) * (calMM[i + 1] - calMM[i]);
  }
  return (fabs(tilt - calTilt[0]) < fabs(tilt - calTilt[NCAL - 1]))
         ? calMM[0] : calMM[NCAL - 1];
}

float mmToTilt(float mm) {
  for (int i = 0; i < NCAL - 1; i++)
    if (mm >= calMM[i] && mm <= calMM[i + 1])
      return calTilt[i] + (mm - calMM[i]) / (calMM[i + 1] - calMM[i]) * (calTilt[i + 1] - calTilt[i]);
  return mm < calMM[0] ? calTilt[0] : calTilt[NCAL - 1];
}

float tiltMin() { return min(calTilt[0], calTilt[NCAL - 1]); }
float tiltMax() { return max(calTilt[0], calTilt[NCAL - 1]); }

int readLDR(int pin) {
  long s = 0;
  for (int i = 0; i < 16; i++) s += analogRead(pin);
  return s / 16;
}

void actuator(int dir) {
  bool on = (dir != 0);
  digitalWrite(R_EN, on);
  digitalWrite(L_EN, on);
  analogWrite(RPWM, dir > 0 ? 255 : 0);
  analogWrite(LPWM, dir < 0 ? 255 : 0);
  if (!on) lastStop = millis();
}

void waitReversePause() {
  while (millis() - lastStop < REVERSE_PAUSE_MS) {}
}

void startHoming() {
  waitReversePause();
  Serial.println("Bazowanie (45 s)... 's' = STOP");
  actuator(-1);
  moveStart = millis();
  state = HOMING;
}

void startMove(float target) {
  target = constrain(target, 0, STROKE_MM);
  float diff = target - posMM;
  if (fabs(diff) < DEAD_MM) return;
  waitReversePause();
  moveDir = diff > 0 ? 1 : -1;
  moveTarget = target;
  moveDuration = (unsigned long)(fabs(diff) / SPEED_MM_S * 1000.0);
  moveStart = millis();
  actuator(moveDir);
  state = MOVING;
}

void stopNow() {
  if (state == MOVING) {
    posMM += moveDir * (millis() - moveStart) / 1000.0 * SPEED_MM_S;
    posMM = constrain(posMM, 0, STROKE_MM);
    movesSinceHome++;
  } else if (state == HOMING) {
    posKnown = false;
  }
  actuator(0);
  state = IDLE;
  manualMode = true;
  Serial.print("STOP. ");
  if (posKnown) { Serial.print("Wysuw ok. "); Serial.print(posMM, 0); Serial.println(" mm"); }
  else Serial.println("Pozycja nieznana -- zrob 'h'.");
  Serial.println("Tryb RECZNY ('r' = powrot do sledzenia)");
}

void updateMotion() {
  unsigned long el = millis() - moveStart;
  if (state == HOMING && el >= HOME_MS) {
    actuator(0);
    state = IDLE;
    posMM = 0; posKnown = true; movesSinceHome = 0;
    parked = false;
    Serial.println("Bazowanie zakonczone, pozycja 0 mm.");
  } else if (state == MOVING && el >= moveDuration) {
    actuator(0);
    state = IDLE;
    posMM = moveTarget;
    movesSinceHome++;
  }
}

void printStatus() {
  DateTime t = rtc.now();
  float az, el;
  sunPosition(t, az, el);
  char buf[24];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
           t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());
  Serial.print("RTC (UTC): "); Serial.println(buf);
  Serial.print("Slonce:  el = "); Serial.print(el, 1);
  Serial.print("  -> wymagane nachylenie = "); Serial.println(90.0 - el, 1);
  if (posKnown) {
    Serial.print("Silownik: "); Serial.print(posMM, 0);
    Serial.print(" mm  (nachylenie ok. "); Serial.print(mmToTilt(posMM), 1); Serial.println(" st.)");
  } else Serial.println("Silownik: pozycja nieznana (zrob 'h')");
  Serial.print("LDR T/B: "); Serial.print(readLDR(LDR_T));
  Serial.print(" / "); Serial.println(readLDR(LDR_B));
  Serial.print("Tryb:    "); Serial.print(manualMode ? "RECZNY" : "AUTO");
  Serial.print(state == IDLE ? ", stoi" : (state == HOMING ? ", bazowanie" : ", w ruchu"));
  Serial.println();
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = cmd.charAt(0);

  if (c == 's') {
    liveLDR = false;
    if (state != IDLE) stopNow();
    else { manualMode = true; Serial.println("STOP, tryb RECZNY"); }
    return;
  }

  if (liveLDR) { liveLDR = false; Serial.println("Koniec podgladu."); if (c == 'l') return; }

  if (c == 'p') { printStatus(); return; }

  if (state != IDLE) { Serial.println("Trwa ruch -- poczekaj albo wpisz 's'."); return; }

  float val = cmd.substring(1).toFloat();
  bool hasVal = cmd.length() > 1;

  switch (c) {
    case 'h': manualMode = true; startHoming(); break;
    case 'x':
      if (!posKnown) { Serial.println("Najpierw 'h'."); break; }
      if (hasVal) { manualMode = true; Serial.print("Ruch na "); Serial.print(val, 0); Serial.println(" mm"); startMove(val); }
      else Serial.println("Uzycie: x120 (0-200 mm)");
      break;
    case 't':
      if (!posKnown) { Serial.println("Najpierw 'h'."); break; }
      if (hasVal) {
        manualMode = true;
        float tl = constrain(val, tiltMin(), tiltMax());
        Serial.print("Nachylenie "); Serial.print(tl, 1);
        Serial.print(" st. -> "); Serial.print(tiltToMM(tl), 0); Serial.println(" mm");
        startMove(tiltToMM(tl));
      } else Serial.println("Uzycie: t35");
      break;
    case 'm': manualMode = true;  Serial.println("Tryb RECZNY"); break;
    case 'r': manualMode = false; lastTrack = 0; Serial.println("Tryb AUTO"); break;
    case 'l': liveLDR = true; Serial.println("Podglad LDR (dowolna komenda konczy)"); break;
    default:  Serial.println("Komendy: p, h, x<mm>, t<kat>, m, r, l, s");
  }
}

void trackStep() {
  DateTime now = rtc.now();
  float az, el;
  sunPosition(now, az, el);

  if (now.day() != lastDay || !posKnown) {
    lastDay = now.day();
    startHoming();
    return;
  }

  if (el > 0) {
    parked = false;
    float tilt  = constrain(90.0 - el, tiltMin(), tiltMax());
    float algMM = tiltToMM(tilt);
    float target = algMM;

    if (USE_OPTICAL) {
      int t = readLDR(LDR_T), b = readLDR(LDR_B);
      if (t + b > SUN_THRESHOLD && abs(t - b) > DEADBAND) {
        float corr = posMM + (t > b ? -OPT_STEP_MM : OPT_STEP_MM);
        target = constrain(corr, algMM - OPT_MAX_DEV_MM, algMM + OPT_MAX_DEV_MM);
      } else if (t + b > SUN_THRESHOLD) {
        target = posMM;
      }
    }
    startMove(target);
  } else if (!parked) {
    startMove(tiltToMM(TILT_PARK));
    parked = true;
    Serial.println("Noc, parkowanie");
  }
}

void setup() {
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(R_EN, OUTPUT);
  pinMode(L_EN, OUTPUT);
  actuator(0);
  Serial.begin(9600);
  Serial.setTimeout(50);

  if (!rtc.begin()) { Serial.println("Brak RTC!"); while (1); }
  Serial.println("Sterownik elewacji. Komendy: p, h, x<mm>, t<kat>, m, r, l, s");
  lastDay = rtc.now().day();
  startHoming();
}

void loop() {
  if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));

  if (state != IDLE) updateMotion();

  unsigned long now = millis();

  if (liveLDR && now - lastLive >= 500) {
    lastLive = now;
    int t = readLDR(LDR_T), b = readLDR(LDR_B);
    Serial.print("T="); Serial.print(t); Serial.print(" B="); Serial.print(b);
    Serial.print(" suma="); Serial.print(t + b);
    Serial.print(" roznica="); Serial.println(t - b);
  }

  if (!manualMode && state == IDLE && (lastTrack == 0 || now - lastTrack >= PERIOD_MS)) {
    lastTrack = now;
    trackStep();
  }
}