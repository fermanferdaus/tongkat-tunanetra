#include <Arduino.h>
#include <NewPing.h>
#include <MedianFilter.h>

// ---------- TCS3200 ------------
#define S0 35
#define S1 36
#define S2 37
#define S3 38
#define OUT_PIN 39 

// ---------- Vibrate motor -------
#define VIB_PIN 20   

// ---------- Ultrasonic SR04M ----
#define TRIG_PIN 1
#define ECHO_PIN 2
#define MAX_DISTANCE 450

NewPing sonar(TRIG_PIN, ECHO_PIN, MAX_DISTANCE);
MedianFilter filter(31, 0);   // filter median dari 31 sampel

// ---------- Buzzer --------------
#define BUZZER_PIN 21

// ---------- Config --------------
const int    BASE_SAMPLES     = 6;
const int    CONFIRM_COUNT    = 5;
unsigned long PULSE_TIMEOUT   = 250000UL;
const unsigned long COLOR_INTERVAL = 200;  // ms, baca warna tiap 0.5 detik
const unsigned long ULTRA_INTERVAL = 100;  // ms, baca ultrasonic tiap 0.1 detik

// Pola vibrate
const unsigned long VIB_ON_MS  = 500;
const unsigned long VIB_OFF_MS = 200;

// Pola buzzer default (akan diubah sesuai jarak)
unsigned long BUZ_ON_MS  = 150;
unsigned long BUZ_OFF_MS = 150;

// Ambang kuning
float MAX_pB_NEAR   = 0.33;
float MIN_pR_NEAR   = 0.35;
float MIN_pG_NEAR   = 0.28;
float RATIO_RG_LOW_NEAR  = 1.00;
float RATIO_RG_HIGH_NEAR = 2.10;
float MIN_RB_NEAR   = 1.40;

// ---------- Variabel global -----
unsigned long tR, tG, tB;
float IR, IG, IB, pR, pG, pB;
int  consecYellow = 0, consecNotYellow = 0;
bool isYellow = false;

unsigned long lastColorRead = 0;
unsigned long lastUltraRead = 0;

float distance = 999;

// Vibrate state
unsigned long vibStartTime = 0;
bool vibPulseActive = false;

// Buzzer state
unsigned long buzStartTime = 0;
bool buzPulseActive = false;

// ================= Utility Functions =================

// ---- TCS3200 ----
unsigned long readPulse(bool s2, bool s3) {
  digitalWrite(S2, s2 ? HIGH : LOW);
  digitalWrite(S3, s3 ? HIGH : LOW);
  unsigned long t = pulseIn(OUT_PIN, LOW, PULSE_TIMEOUT);
  if (t == 0) t = PULSE_TIMEOUT;
  return t;
}

unsigned long readChannelMedian(bool s2, bool s3) {
  unsigned long a = readPulse(s2,s3);
  unsigned long b = readPulse(s2,s3);
  unsigned long c = readPulse(s2,s3);
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void readColor() {
  unsigned long accR=0, accG=0, accB=0;
  for (int i=0;i<BASE_SAMPLES;i++) {
    accR += readChannelMedian(false, false); // RED
    accG += readChannelMedian(true,  true ); // GREEN
    accB += readChannelMedian(false, true ); // BLUE
  }
  tR = accR / BASE_SAMPLES;
  tG = accG / BASE_SAMPLES;
  tB = accB / BASE_SAMPLES;
}

bool decideYellow() {
  IR = 1.0f / (float)tR;
  IG = 1.0f / (float)tG;
  IB = 1.0f / (float)tB;
  float Itot = IR + IG + IB;
  if (Itot <= 0) return false;

  pR = IR / Itot;  
  pG = IG / Itot;  
  pB = IB / Itot;
  float ratioRG = IR / IG;
  float ratioRB = IR / IB;

  bool nearYellow =
    (pB <= MAX_pB_NEAR) &&
    (pR >= MIN_pR_NEAR) &&
    (pG >= MIN_pG_NEAR) &&
    (ratioRG >= RATIO_RG_LOW_NEAR && ratioRG <= RATIO_RG_HIGH_NEAR) &&
    (ratioRB >= MIN_RB_NEAR);

  bool farYellow =
    (ratioRG >= 0.8 && ratioRG <= 1.2) &&
    (IB < (IR+IG)/2 * 0.95);

  return (nearYellow || farYellow);
}

void updateState(bool y) {
  if (y) { consecYellow++; consecNotYellow = 0; }
  else   { consecNotYellow++; consecYellow = 0; }

  if (!isYellow && consecYellow >= CONFIRM_COUNT)        isYellow = true;
  else if (isYellow && consecNotYellow >= CONFIRM_COUNT) isYellow = false;
}

// ---- Vibrate motor ----
void handleVibrate(bool active) {
  static unsigned long lastToggle = 0;
  static bool vibState = false;
  unsigned long now = millis();

  if (active) {
    if (vibState) {
      // sedang ON
      if (now - lastToggle >= VIB_ON_MS) {
        vibState = false;
        lastToggle = now;
        digitalWrite(VIB_PIN, LOW);
      }
    } else {
      // sedang OFF
      if (now - lastToggle >= VIB_OFF_MS) {
        vibState = true;
        lastToggle = now;
        digitalWrite(VIB_PIN, HIGH);
      }
    }
  } else {
    // kalau warna kuning terdeteksi → selalu mati
    vibState = false;
    digitalWrite(VIB_PIN, LOW);
  }
}

// ---- Ultrasonic ----
float readDistanceCM() {
  unsigned int uS = sonar.ping();  // waktu pantul (µs)
  filter.in(uS);
  unsigned int val = filter.out();
  float dist = val / US_ROUNDTRIP_CM;
  if (dist <= 0 || dist > MAX_DISTANCE) dist = MAX_DISTANCE;
  return dist;
}

// ---- Buzzer adaptif (70–100 cm) ----
void handleBuzzer(float dist) {
  unsigned long now = millis();

  if (dist >= 60.0 && dist <= 100.0) {
    // mapping jarak → tempo buzzer
    // dekat 60 cm = cepat (ON/OFF 100 ms), jauh 100 cm = lambat (ON/OFF 400 ms)
    unsigned long interval = map((int)dist, 60, 100, 100, 400);
    BUZ_ON_MS = interval / 2;
    BUZ_OFF_MS = interval / 2;

    if (!buzPulseActive) {
      buzPulseActive = true;
      buzStartTime = now;
      digitalWrite(BUZZER_PIN, HIGH);
    } else {
      if (now - buzStartTime >= BUZ_ON_MS) {
        digitalWrite(BUZZER_PIN, LOW);
        if (now - buzStartTime >= BUZ_ON_MS + BUZ_OFF_MS) {
          buzPulseActive = false;
        }
      }
    }
  } else {
    digitalWrite(BUZZER_PIN, LOW);
    buzPulseActive = false;
  }
}

// ---- Print status ----
void printResult() {
  Serial.print(isYellow ? "KUNING" : "BUKAN KUNING");
  Serial.print(" | Vibrate: ");
  Serial.print(isYellow ? "OFF" : "ON");
  Serial.print(" | Dist: ");
  Serial.print(distance);
  Serial.print(" cm | Buzzer: ");
  if (distance >= 60.0 && distance <= 100.0) Serial.println("ON");
  else Serial.println("OFF");
}

// ================= Arduino Core =================
void setup() {
  Serial.begin(115200);

  pinMode(S0, OUTPUT); pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT); pinMode(S3, OUTPUT);
  pinMode(OUT_PIN, INPUT);

  digitalWrite(S0, HIGH);
  digitalWrite(S1, LOW);

  pinMode(VIB_PIN, OUTPUT);
  digitalWrite(VIB_PIN, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println("Deteksi KUNING + Vibrate + Ultrasonic + Buzzer adaptif (60–100 cm)");
}

void loop() {
  unsigned long now = millis();

  // baca warna tiap 200 ms
  if (now - lastColorRead >= COLOR_INTERVAL) {
    lastColorRead = now;
    readColor();
    bool y = decideYellow();
    updateState(y);
    printResult();
  }

  // baca ultrasonic tiap 200 ms
  if (now - lastUltraRead >= ULTRA_INTERVAL) {
    lastUltraRead = now;
    distance = readDistanceCM();
  }

  // handle vibrate & buzzer non-blocking
  handleVibrate(!isYellow);
  handleBuzzer(distance);
}
