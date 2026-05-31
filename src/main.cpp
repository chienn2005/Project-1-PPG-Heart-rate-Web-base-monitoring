#include <Arduino.h>
#include <Firebase_ESP_Client.h>
#include <WiFi.h>
#include <math.h>

#include "addons/RTDBHelper.h"
#include "addons/TokenHelper.h"

// ==========================================
// 1. THÔNG TIN WI-FI VÀ FIREBASE
// ==========================================
#define WIFI_SSID "Chien"
#define WIFI_PASSWORD "@12356789"
#define API_KEY "AIzaSyDIxmxMe3R0XwQGow_z7y9Ewppj3c-dGWk"
#define DATABASE_URL                                                           \
  "do-an-nhip-tim-default-rtdb.asia-southeast1.firebasedatabase.app"

// ==========================================
// 2. CLASS XỬ LÝ NHỊP TIM
// ==========================================
class PPGHeartRate {
public:
  uint16_t samplePeriodMs =
      10; // Chu kỳ lấy mẫu (ms) - ảnh hưởng đến tần số lấy mẫu (100Hz)
  float tauSignalMs =
      40.0f; // Hằng số thời gian bộ lọc thông thấp (khử nhiễu tần số cao)
  float tauBaselineMs =
      700.0f; // Hằng số thời gian bộ lọc lấy nền (khử trôi dạt baseline)
  float tauEnvelopeMs =
      250.0f; // Hằng số thời gian lấy đường bao biên độ (envelope)
  float thresholdScale =
      0.60f; // Tỷ lệ lấy ngưỡng động dựa trên đường bao (60% biên độ)
  float minPeakThreshold =
      18.0f; // Ngưỡng cứng tối thiểu để nhận diện đỉnh (tránh nhiễu nhỏ)
  float hysteresisFactor = 0.50f; // Hệ số trễ giảm ngưỡng sườn xuống (tránh
                                  // nhận diện đỉnh kép do nhiễu)
  uint16_t refractoryMs =
      300; // Thời gian trơ (khoảng thời gian cấm nhận đỉnh mới sau đỉnh trước)
  uint16_t minPeakWidthMs =
      25; // Độ rộng tối thiểu của đỉnh (loại bỏ nhiễu xung gai ngắn)
  uint16_t minIBIMs =
      300; // Khoảng cách nhịp (IBI) tối thiểu ~ tương đương max 200 BPM
  uint16_t maxIBIMs =
      2000; // Khoảng cách nhịp (IBI) tối đa ~ tương đương min 30 BPM
  uint16_t signalLostTimeoutMs =
      2500; // Thời gian tối đa không có nhịp để báo mất tín hiệu ngón tay
  static constexpr uint8_t BPM_AVG_SIZE =
      10; // Kích thước cửa sổ tính trung bình trượt cho BPM

  bool shouldSample(uint32_t nowMs) {
    if ((uint32_t)(nowMs - lastSampleMs) >= samplePeriodMs) {
      lastSampleMs = nowMs;
      return true;
    }
    return false;
  }

  bool update(int rawAdc, uint32_t nowMs) {
    return processSample((float)rawAdc, nowMs);
  }

  void reset() {
    initialized = false;
    lastSampleMs = 0;
    lastProcessMs = 0;
    lastBeatMs = 0;
    haveLastBeat = false;
    inPeak = false;
    signalLP = 0.0f;
    baselineLP = 0.0f;
    acSignal = 0.0f;
    envelope = 0.0f;
    threshold = 0.0f;
    peakValue = 0.0f;
    peakStartMs = 0;
    peakTimeMs = 0;
    ibiMs = 0;
    bpmInstant = 0.0f;
    bpmSmoothed = 0.0f;
    bpmCount = 0;
    bpmIndex = 0;
    for (uint8_t i = 0; i < BPM_AVG_SIZE; i++)
      bpmBuffer[i] = 0.0f;
  }

  float getFiltered() const { return signalLP; }
  float getBaseline() const { return baselineLP; }
  float getAC() const { return acSignal; }
  float getEnvelope() const { return envelope; }
  float getThreshold() const { return threshold; }
  float getInstantBPM() const { return bpmInstant; }
  float getBPM() const { return bpmSmoothed; }
  uint32_t getIBI() const { return ibiMs; }
  bool isStable() const { return bpmCount >= 10; }

private:
  bool initialized = false;
  uint32_t lastSampleMs = 0;
  uint32_t lastProcessMs = 0;
  uint32_t lastBeatMs = 0;
  float signalLP = 0.0f;
  float baselineLP = 0.0f;
  float acSignal = 0.0f;
  float envelope = 0.0f;
  float threshold = 0.0f;
  bool haveLastBeat = false;
  bool inPeak = false;
  uint32_t peakStartMs = 0;
  uint32_t peakTimeMs = 0;
  float peakValue = 0.0f;
  uint32_t ibiMs = 0;
  float bpmInstant = 0.0f;
  float bpmSmoothed = 0.0f;
  float bpmBuffer[BPM_AVG_SIZE] = {0};
  uint8_t bpmIndex = 0;
  uint8_t bpmCount = 0;

  static float emaStep(float prev, float x, float dtMs, float tauMs) {
    float alpha = dtMs / (tauMs + dtMs);
    return prev + alpha * (x - prev);
  }

  void pushBPM(float bpm) {
    bpmBuffer[bpmIndex] = bpm;
    bpmIndex = (bpmIndex + 1) % BPM_AVG_SIZE;
    if (bpmCount < BPM_AVG_SIZE)
      bpmCount++;
    float sum = 0.0f;
    for (uint8_t i = 0; i < bpmCount; i++)
      sum += bpmBuffer[i];
    bpmSmoothed = sum / bpmCount;
  }

  void clearBPMBuffer() {
    bpmCount = 0;
    bpmIndex = 0;
    bpmInstant = 0.0f;
    bpmSmoothed = 0.0f;
    ibiMs = 0;
    for (uint8_t i = 0; i < BPM_AVG_SIZE; i++)
      bpmBuffer[i] = 0.0f;
  }

  bool processSample(float raw, uint32_t nowMs) {
    if (!initialized) {
      initialized = true;
      lastProcessMs = nowMs;
      signalLP = raw;
      baselineLP = raw;
      acSignal = 0.0f;
      envelope = 0.0f;
      threshold = minPeakThreshold;
      return false;
    }

    if (haveLastBeat && (uint32_t)(nowMs - lastBeatMs) > signalLostTimeoutMs) {
      haveLastBeat = false;
      inPeak = false;
      clearBPMBuffer();
    }

    float dtMs = (float)((nowMs > lastProcessMs) ? (nowMs - lastProcessMs) : 1);
    lastProcessMs = nowMs;

    signalLP = emaStep(signalLP, raw, dtMs, tauSignalMs);
    baselineLP = emaStep(baselineLP, signalLP, dtMs, tauBaselineMs);
    acSignal = signalLP - baselineLP;
    envelope = emaStep(envelope, fabsf(acSignal), dtMs, tauEnvelopeMs);

    threshold = fmaxf(minPeakThreshold, envelope * thresholdScale);
    float lowThreshold = threshold * hysteresisFactor;

    if (!inPeak) {
      bool refractoryOK =
          (!haveLastBeat) || ((uint32_t)(nowMs - lastBeatMs) >= refractoryMs);
      if (refractoryOK && acSignal >= threshold) {
        inPeak = true;
        peakStartMs = nowMs;
        peakTimeMs = nowMs;
        peakValue = acSignal;
      }
    } else {
      if (acSignal > peakValue) {
        peakValue = acSignal;
        peakTimeMs = nowMs;
      }

      if (acSignal <= lowThreshold) {
        uint32_t peakWidth = nowMs - peakStartMs;
        inPeak = false;
        if (peakWidth < minPeakWidthMs)
          return false;
        return registerBeat(peakTimeMs);
      }

      if ((uint32_t)(nowMs - peakStartMs) > 400) {
        inPeak = false;
      }
    }
    return false;
  }

  bool registerBeat(uint32_t beatMs) {
    if (!haveLastBeat) {
      lastBeatMs = beatMs;
      haveLastBeat = true;
      return false;
    }
    uint32_t currentIBI = beatMs - lastBeatMs;
    if (currentIBI < minIBIMs || currentIBI > maxIBIMs)
      return false;
    ibiMs = currentIBI;
    lastBeatMs = beatMs;
    bpmInstant = 60000.0f / (float)ibiMs;
    pushBPM(bpmInstant);
    return true;
  }
};

// ==========================================
// 3. KHỞI TẠO BIẾN
// ==========================================
PPGHeartRate hr;
const int PPG_PIN = 34;

// Chỉ dùng 1 làn duy nhất để tiết kiệm RAM
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
bool signupOK = false;

// Đặt ở mức 100ms để cân bằng giữa độ mượt của Web và độ bền của mạng
uint32_t lastSendWaveMs = 0;
const uint16_t SEND_WAVE_PERIOD = 100;

uint32_t lastSendBpmMs = 0;
const uint16_t SEND_BPM_PERIOD = 3000;

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Dang ket noi Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(300);
  }
  Serial.println("\nDa ket noi Wi-Fi!");

  config.api_key = String(API_KEY);
  config.database_url = String(DATABASE_URL);

  if (Firebase.signUp(&config, &auth, "", "")) {
    Serial.println("Firebase dang nhap thanh cong");
    signupOK = true;
  } else {
    Serial.println("Loi dang nhap Firebase, vui long kiem tra lai thong tin!");
  }

  config.token_status_callback = tokenStatusCallback;

  // Cấp RAM cho 1 làn duy nhất hoạt động
  fbdo.setBSSLBufferSize(4096, 1024);
  fbdo.setResponseSize(1024);

  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);
}

void loop() {
  uint32_t now = millis();

  if (hr.shouldSample(now)) {
    int raw = analogRead(PPG_PIN);
    bool beatDetected = hr.update(raw, now);

    // IN NHỊP TIM RA MÀN HÌNH MÁY TÍNH
    if (beatDetected) {
      Serial.print("BPM: ");
      Serial.println(hr.getBPM(), 1);
    }

    // ===============================================
    // PHÂN LUỒNG GIAO THÔNG (TRÁNH ĐÂM XE 1 LÀN)
    // ===============================================
    // Chỉ kích hoạt gửi khi đồng hồ Wave báo đến hẹn (mỗi 100ms)
    if (now - lastSendWaveMs >= SEND_WAVE_PERIOD) {
      lastSendWaveMs = now; // Đặt lại đồng hồ Wave

      // ƯU TIÊN 1: NẾU ĐẾN HẸN 3 GIÂY -> GỬI NHỊP TIM
      if (now - lastSendBpmMs >= SEND_BPM_PERIOD && hr.isStable()) {
        lastSendBpmMs = now; // Đặt lại đồng hồ BPM
        if (Firebase.ready() && signupOK) {
          Firebase.RTDB.setIntAsync(&fbdo, "HeartRate/BPM", (int)hr.getBPM());
        }
      }
      // ƯU TIÊN 2: KHÔNG NHỊP TIM -> GỬI SÓNG
      else {
        if (Firebase.ready() && signupOK) {
          Firebase.RTDB.setIntAsync(&fbdo, "HeartRate/Wave_Value",
                                    (int)hr.getFiltered());
        }
      }
    }
  }
}