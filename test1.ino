// Raspberry Pi Pico / Pico W + AD8232
// Arduino IDE -> Serial Plotter 觀測：兩欄「raw_V filtered_V」

const int   ECG_PIN   = A0;     // A0 = GPIO26 = ADC0
const float VREF      = 3.3;
const int   ADC_BITS  = 12;     // RP2040 支援 12-bit
const float ADC_MAX   = (1 << ADC_BITS) - 1;

const uint32_t FS        = 200;                // 取樣率（Hz）
const uint32_t PERIOD_US = 1000000UL / FS;
const int      OS_N      = 2;                  // oversampling 次數

// ----------- 高通去基線（~0.7 Hz）-----------
const float HP_FC = 0.7f;                      // 截止頻率
// 一階高通: y[n] = a*(y[n-1] + x[n] - x[n-1]), a = RC/(RC+Ts), RC=1/(2πfc)
float hp_a;
float x_prev = 0.0f, hp_prev = 0.0f;

// ----------- 50/60 Hz 陷波（雙二階 IIR）-----------
const float F_NOTCH = 60.0f;                   // 台灣實務：60 Hz
const float NOTCH_R = 0.97f;                   // 0.95~0.99，越靠近1越窄
// biquad: b0=1, b1=-2cos(w0), b2=1; a0=1, a1=-2r cos(w0), a2=r^2
float nb0=1.0f, nb1=0.0f, nb2=1.0f, na1=0.0f, na2=0.0f;
float z1=0.0f, z2=0.0f;  // Direct Form II

void setupBiquadNotch(float fs, float f0, float r) {
  float w0 = 2.0f * 3.14159265359f * f0 / fs;
  float c  = cosf(w0);
  nb1 = -2.0f * c;
  na1 = -2.0f * r * c;
  na2 = r * r;
}

float biquadNotch(float x) {
  // Direct Form II Transposed
  float y = nb0 * x + z1;
  z1 = nb1 * x - na1 * y + z2;
  z2 = nb2 * x - na2 * y;
  return y;
}

void setup() {
  pinMode(ECG_PIN, INPUT);
  analogReadResolution(ADC_BITS);
  Serial.begin(115200);
  while (!Serial) { ; }
  delay(100);

  // 高通係數
  float Ts = 1.0f / FS;
  float RC = 1.0f / (2.0f * 3.14159265359f * HP_FC);
  hp_a = RC / (RC + Ts);

  // 陷波器係數
  setupBiquadNotch(FS, F_NOTCH, NOTCH_R);

  // Plotter 建議：把「Interpolate」關掉，看真實取樣點
}

void loop() {
  static uint32_t t0 = micros();
  static uint32_t next_t = t0;

  uint32_t now = micros();
  if ((int32_t)(now - next_t) >= 0) {
    // oversampling
    int acc = 0;
    for (int i = 0; i < OS_N; ++i) {
      acc += analogRead(ECG_PIN);
    }
    float raw = (acc / (float)OS_N);
    float raw_V = (raw / ADC_MAX) * VREF;

    // 高通去基線（處理「電壓」值）
    float hp = hp_a * (hp_prev + raw_V - x_prev);
    x_prev  = raw_V;
    hp_prev = hp;

    // 60/50 Hz 陷波
    float filt = biquadNotch(hp);

    // 輕度平滑（3 點移動平均，可關）
    static float q0=0, q1=0, q2=0;
    q2 = q1; q1 = q0; q0 = filt;
    float filt_ma = (q0 + q1 + q2) / 3.0f;

    // 輸出到 Serial Plotter（兩欄：raw, filtered）
    Serial.print(raw_V, 4);
    Serial.print(',');
    Serial.println(filt_ma, 4);

    // 對齊節拍
    next_t += PERIOD_US;
    if ((int32_t)(now - next_t) > 0) next_t = now + PERIOD_US;
  }
}
