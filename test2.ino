// === Raspberry Pi Pico / Pico W + AD8232 ===
// 串流 (CSV)：raw_V, filtered_V, BPM
// R 波判定：filt 由下往上超過 +0.5V 記一次；必須先回到 <=0V 才可再計
// BPM = 過去 15 秒內 R 峰數 × 4（滑動視窗；前 15 秒輸出 0）

#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---- 硬體設定 ----
const int   ECG_PIN   = A0;     // AD8232 OUTPUT -> A0(GPIO26)
const float VREF      = 3.3;
const int   ADC_BITS  = 12;
const float ADC_MAX   = (1 << ADC_BITS) - 1;

// ---- 取樣設定 ----
const uint32_t FS        = 250;                 // 取樣率 Hz
const uint32_t PERIOD_US = 1000000UL / FS;
const int      OS_N      = 4;                   // oversampling

// ---- 濾波設定 ----
const float HP_FC   = 0.7f;                     // 高通截止（去基線）
const float F_NOTCH = 60.0f;                    // 供電頻率：台灣多 60；若 50Hz 改 50.0f
const float NOTCH_R = 0.97f;                    // 陷波窄度（0.95~0.99 越窄）
float hp_a, x_prev = 0.0f, hp_prev = 0.0f;
float nb0=1.0f, nb1=0.0f, nb2=1.0f, na1=0.0f, na2=0.0f;
float z1=0.0f, z2=0.0f;

void setupBiquadNotch(float fs, float f0, float r){
  float w0 = 2.0f * (float)M_PI * f0 / fs, c = cosf(w0);
  nb1 = -2.0f * c;  na1 = -2.0f * r * c;  na2 = r*r;
}
float biquadNotch(float x){
  float y = nb0 * x + z1;
  z1 = nb1 * x - na1 * y + z2;
  z2 = nb2 * x - na2 * y;
  return y;
}
float smooth3(float x){ static float q0=0,q1=0,q2=0; q2=q1; q1=q0; q0=x; return (q0+q1+q2)/3.0f; }

// ---- 固定門檻偵測參數 ----
const float R_THRESH    = 0.5f;   // 由下往上跨越此值 → 計一次
const float REARM_LEVEL = 0.0f;   // 需回落到 <= 0V 才能重新計
const int   REF_MS      = 220;    // 可選：最小間隔(不應期)避免毛刺雙算，想完全不用可設 0

// ---- 15 秒滑動視窗：R 峰時間戳環形佇列 ----
const uint32_t WIN_US = 15UL * 1000000UL;      // 15 秒 (us)
const int PEAK_BUF = 512;
uint32_t peak_ts[PEAK_BUF];
int peak_head = 0, peak_tail = 0;

int peakCount() {
  int n = peak_head - peak_tail;
  if (n < 0) n += PEAK_BUF;
  return n;
}
void pushPeak(uint32_t t){
  peak_ts[peak_head] = t;
  peak_head = (peak_head + 1) % PEAK_BUF;
  if (peak_head == peak_tail) peak_tail = (peak_tail + 1) % PEAK_BUF; // 滿了丟最舊
}
void popOldPeaks(uint32_t now){
  while (peak_tail != peak_head){
    uint32_t t = peak_ts[peak_tail];
    if ((uint32_t)(now - t) > WIN_US) peak_tail = (peak_tail + 1) % PEAK_BUF;
    else break;
  }
}

void setup(){
  pinMode(ECG_PIN, INPUT);
  analogReadResolution(ADC_BITS);
  Serial.begin(115200);
  while(!Serial){;}
  delay(100);

  // 高通係數
  float Ts = 1.0f / FS, RC = 1.0f / (2.0f * (float)M_PI * HP_FC);
  hp_a = RC / (RC + Ts);

  // 陷波器
  setupBiquadNotch(FS, F_NOTCH, NOTCH_R);
}

void loop(){
  static uint32_t t0 = micros();
  static uint32_t next_t = t0;

  // 門檻偵測狀態
  static bool     armed = true;               // true 表示「已重新武裝、可計數」
  static uint32_t last_peak_us = 0;           // 可選：配合 REF_MS 使用

  uint32_t now = micros();
  if ((int32_t)(now - next_t) >= 0){
    // --- ADC oversampling ---
    int acc=0; for(int i=0;i<OS_N;++i) acc += analogRead(ECG_PIN);
    float raw = acc / (float)OS_N;
    float raw_V = (raw / ADC_MAX) * VREF;

    // --- 濾波：高通 -> 陷波 -> 平滑 ---
    float hp = hp_a * (hp_prev + raw_V - x_prev);
    x_prev = raw_V; hp_prev = hp;
    float notch = biquadNotch(hp);
    float filt  = smooth3(notch);             // 用這個來做 0.5V 門檻判定

    // --- 固定門檻 + 重新武裝邏輯 ---
    if (armed) {
      // 可計數狀態：filt 由下往上跨越 0.5V
      if (filt > R_THRESH) {
        // （可選）最小間隔：避免非常近的毛刺
        bool ok_ref = true;
        if (REF_MS > 0 && last_peak_us != 0) {
          ok_ref = (now - last_peak_us) >= (uint32_t)REF_MS * 1000UL;
        }
        if (ok_ref) {
          pushPeak(now);
          last_peak_us = now;
          armed = false;                      // 直到回到 <= 0V 才能再計
        }
      }
    } else {
      // 未武裝狀態：等待回到 <= 0V 才 re-arm
      if (filt <= REARM_LEVEL) {
        armed = true;
      }
    }

    // --- 計算滑動視窗 15 秒 BPM ---
    popOldPeaks(now);                         // 丟掉 15 秒前的峰
    float bpm_out = 0.0f;
    if ((uint32_t)(now - t0) >= WIN_US) {
      bpm_out = peakCount() * 4.0f;          // 15 秒 ×4 = 每分鐘
    }

    // --- 串流輸出：raw_V, filtered_V, BPM（純數字 CSV）---
    Serial.print(raw_V, 4);
    Serial.print(',');
    Serial.print(filt, 4);
    Serial.print(',');
    Serial.println(bpm_out, 1);

    // 對齊取樣節拍
    next_t += PERIOD_US;
    if ((int32_t)(now - next_t) > 0) next_t = now + PERIOD_US;
  }
}