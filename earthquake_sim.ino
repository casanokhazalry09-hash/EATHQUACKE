#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <time.h>
#include <math.h>

// ---------- SETTINGS ----------
const char* WIFI_SSID   = "ALHN-353A2.4G";
const char* WIFI_PASS   = "76fFV4U4Qx";
const char* SERVER_BASE = "http://192.168.1.104:3000"; 
const char* DEVICE_ID   = "esp32-01";

#define BUZZER 25
#define LED_G 26
#define LED_Y 14
#define LED_R 27
#define BTN_TRIGGER 33
#define BTN_RESET 32

LiquidCrystal_I2C lcd(0x27, 16, 2);   // try 0x3F if blank

// ---------- SAMPLING ----------
const float FS = 100.0;               // samples per second
const unsigned long DT_US = 10000;    // 1 / FS
const int N = 256;                    // samples kept per event for frequency analysis
float buf[N];
int bufN = 0;

// ---------- STA/LTA DETECTOR ----------
float sta = 0.002, lta = 0.002;
bool inEvent = false;
unsigned long tStart = 0, tPeak = 0;
float peakG = 0;
int calmCount = 0;

// ---------- STATE ----------
enum State { STABLE, MINOR, STRONG };
State state = STABLE;
unsigned long stateSince = 0;

// ---------- SIMULATED SHAKING (replace readAccelG with MPU6050 later) ----------
bool simActive = false;
unsigned long simStart = 0;
float simAmp = 0;

float noise() { return (random(-100, 101) / 100.0f) * 0.003f; }

// Returns acceleration in g with the resting baseline already removed.
float readAccelG() {
  float x = noise();
  if (simActive) {
    float t = (millis() - simStart) / 1000.0f;
    if (t < 1.5f) {
      x += 0.15f * simAmp * sinf(2 * PI * 9.0f * t);               // P-wave: weak, fast (9 Hz)
    } else if (t < 6.0f) {
      float ts = t - 1.5f;
      x += simAmp * expf(-ts / 2.5f) * sinf(2 * PI * 2.5f * ts) * fminf(1.0f, ts / 0.3f); // S-wave: strong, slow (2.5 Hz)
    } else {
      simActive = false;
    }
  }
  return x;
}

void startSim(float amp) {
  if (simActive || inEvent) return;
  simAmp = amp * random(80, 121) / 100.0f;
  simStart = millis();
  simActive = true;
}

// ---------- HELPERS ----------
void setLeds(State s) {
  digitalWrite(LED_G, s == STABLE);
  digitalWrite(LED_Y, s == MINOR);
  digitalWrite(LED_R, s == STRONG);
}

void showLcd(const char* l1, const char* l2) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(l1);
  lcd.setCursor(0, 1); lcd.print(l2);
}

void setState(State s) {
  state = s;
  stateSince = millis();
  setLeds(s);
  digitalWrite(BUZZER, s == STRONG ? HIGH : LOW);
  if (s == STABLE) showLcd("SYSTEM STABLE", "Monitoring...");
  if (s == MINOR)  showLcd("MINOR TREMOR", "Stay alert");
  if (s == STRONG) showLcd("EARTHQUAKE", "DETECTED!");
}

String isoTime() {
  struct tm t;
  if (!getLocalTime(&t)) return "";
  char b[30];
  strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%S", &t);
  return String(b);
}

void postJson(const char* path, const String& body) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("POST skipped: WiFi not connected");
    return;
  }
  HTTPClient http;
  String url = String(SERVER_BASE) + path;
  http.begin(url);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(body);
  Serial.printf("POST %s -> %d\n", url.c_str(), code);
  http.end();
}
// Dominant frequency (0.5 - 20 Hz) using a Hann-windowed DFT
float computeFreq(int n) {
  if (n < 64) return 0;
  float mean = 0;
  for (int i = 0; i < n; i++) mean += buf[i];
  mean /= n;
  int kmin = max(1, (int)ceilf(0.5f * n / FS));
  int kmax = (int)(20.0f * n / FS);
  float best = 0; int bestK = 0;
  for (int k = kmin; k <= kmax; k++) {
    float re = 0, im = 0;
    for (int i = 0; i < n; i++) {
      float w = 0.5f - 0.5f * cosf(2 * PI * i / (n - 1));
      float v = (buf[i] - mean) * w;
      float ang = 2 * PI * k * i / n;
      re += v * cosf(ang);
      im -= v * sinf(ang);
    }
    float m = re * re + im * im;
    if (m > best) { best = m; bestK = k; }
  }
  return bestK * FS / n;
}

// ---------- EVENT HANDLING ----------
void startEvent() {
  inEvent = true;
  tStart = millis();
  tPeak = tStart;
  peakG = 0;
  bufN = 0;
  calmCount = 0;
  Serial.println("Trigger: wave arrival detected");
}

void endEvent() {
  inEvent = false;
  unsigned long dur = millis() - tStart;
  float hz = computeFreq(bufN);
  unsigned long sMs = tPeak - tStart;

  Serial.printf("Event end: peak=%.3f g, freq=%.2f Hz, duration=%lu ms\n", peakG, hz, dur);

  if (peakG < 0.05f) { setState(STABLE); return; }   // too small, ignore

  const char* sev = peakG > 0.15f ? "strong" : "minor";
  String body = "{\"device_id\":\"" + String(DEVICE_ID) +
                "\",\"peak_g\":" + String(peakG, 3) +
                ",\"duration_ms\":" + String(dur) +
                ",\"dominant_hz\":" + String(hz, 2) +
                ",\"s_wave_ms\":" + String(sMs) +
                ",\"severity\":\"" + sev +
                "\",\"time\":\"" + isoTime() + "\"}";
  postJson("/api/events", body);

  char line[17];
  snprintf(line, sizeof(line), "%.2fg %.1fHz", peakG, hz);
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(line);
  stateSince = millis();
}

void processSample(float g) {
  float a = fabsf(g);
  sta += (a - sta) / 50.0f;                 // about 0.5 s window
  if (!inEvent) lta += (a - lta) / 1000.0f; // about 10 s window, frozen during an event
  float ratio = sta / (lta + 0.0005f);

  if (!inEvent && ratio > 4.0f && sta > 0.012f) startEvent();

  if (inEvent) {
    if (a > peakG) { peakG = a; tPeak = millis(); }
    if (bufN < N) buf[bufN++] = g;

    State want = peakG > 0.15f ? STRONG : (peakG > 0.05f ? MINOR : STABLE);
    if (want > state) setState(want);       // only escalate while the event is running

    if (sta < 0.008f) calmCount++; else calmCount = 0;
    if (calmCount > 150 || millis() - tStart > 15000) endEvent();
  }
}

// ---------- BUTTONS ----------
bool pressing = false;
unsigned long pressStart = 0;
bool strongStarted = false;

void handleButtons() {
  bool down = digitalRead(BTN_TRIGGER) == LOW;
  if (down && !pressing) { pressing = true; pressStart = millis(); strongStarted = false; }
  if (pressing && !strongStarted && millis() - pressStart >= 2000) {
    strongStarted = true;
    startSim(0.30f);                        // held 2 s = strong earthquake
  }
  if (!down && pressing) {
    pressing = false;
    if (!strongStarted) startSim(0.10f);    // short press = minor tremor
  }

  if (digitalRead(BTN_RESET) == LOW) {
    simActive = false;
    inEvent = false;
    setState(STABLE);
  }
}

// ---------- MAIN ----------
void setup() {
  Serial.begin(115200);
  pinMode(BUZZER, OUTPUT);
  pinMode(LED_G, OUTPUT); pinMode(LED_Y, OUTPUT); pinMode(LED_R, OUTPUT);
  pinMode(BTN_TRIGGER, INPUT_PULLUP);
  pinMode(BTN_RESET, INPUT_PULLUP);

  lcd.init(); lcd.backlight();
  showLcd("Connecting WiFi", "");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(300);


  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK, ESP32 IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi FAILED");
  }

  configTime(8 * 3600, 0, "pool.ntp.org");  // Philippines is UTC+8
  setState(STABLE);
}

void loop() {
  static unsigned long nextTick = micros();
  static unsigned long lastBeat = 0;

  handleButtons();

  if ((long)(micros() - nextTick) >= 0) {
    nextTick += DT_US;
    processSample(readAccelG());
  }

  if (!inEvent && state != STABLE && millis() - stateSince > 10000) setState(STABLE);

  if (millis() - lastBeat > 30000) {
    lastBeat = millis();
    postJson("/api/heartbeat", "{\"device_id\":\"" + String(DEVICE_ID) + "\"}");
  }
}