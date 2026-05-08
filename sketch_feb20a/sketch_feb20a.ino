#include <MAVLink.h>
#include <Wire.h>
#include "Adafruit_VL53L1X.h"

// --- 설정 및 변수 ---
#define MUX_ADDR 0x70
#define N 4

mavlink_message_t mav_msg;
uint8_t mav_buf[MAVLINK_MAX_PACKET_LEN];
unsigned long last_hb_ms = 0;
unsigned long last_dist_ms = 0;

Adafruit_VL53L1X s[N];
int16_t filtDist[N] = {0};
int current_sensor_index = 0;

// MAVLink 방향 상수 매핑 (PX4 표준) 
// 0: Forward, 12: Backward, 4: Right, 6: Left (기체 배치에 따라 확인 필요)
uint8_t sensor_orientations[N] = {
  MAV_SENSOR_ROTATION_NONE,      // i=0: 전방 (0)
  MAV_SENSOR_ROTATION_PITCH_180, // i=1: 후방 (12)
  MAV_SENSOR_ROTATION_YAW_90,    // i=2: 우측 (4)
  MAV_SENSOR_ROTATION_YAW_270    // i=3: 좌측 (6)
};

void muxSelect(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  
  // 1. UART 속도 설정 (교수님 지시사항: 57600) [cite: 91]
  Serial1.setTX(0);
  Serial1.setRX(1);
  Serial1.begin(57600);  

  // 2. I2C 속도 상향 (교수님 지시사항: 400Kbps)
  Wire.begin();
  Wire.setClock(400000);

  for (int i = 0; i < N; i++) {
    muxSelect(i);
    if (s[i].begin(0x29, &Wire)) {
      s[i].startRanging();
      Serial.print("✅ Sensor "); Serial.print(i); Serial.println(" Online");
    }
  }
  Serial.println("--- MAVLink Obstacle Avoidance System Ready ---");
}

void loop() {
  unsigned long now = millis();

  // 1. 센서 데이터 읽기 (비차단 방식)
  for (int i = 0; i < N; i++) {
    muxSelect(i);
    if (s[i].dataReady()) {
      int16_t d = s[i].distance(); // mm 단위
      s[i].clearInterrupt();
      if (d > 0 && d < 4000) filtDist[i] = d;
    }
  }

  // 2. MAVLink Heartbeat (1초마다 전송)
  if (now - last_hb_ms >= 1000) {
    last_hb_ms = now;
    mavlink_msg_heartbeat_pack(1, 191, &mav_msg, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    uint16_t len = mavlink_msg_to_send_buffer(mav_buf, &mav_msg);
    Serial1.write(mav_buf, len);
  }

  // 3. 거리 데이터 전송 (10ms마다 전송하여 4개 센서가 빠르게 업데이트되도록 함)
  if (now - last_dist_ms >= 10) {
    last_dist_ms = now;

    int i = current_sensor_index;
    uint16_t dist_cm = filtDist[i] / 10; // mm -> cm 변환 [cite: 105]

    // 교수님 가이드 기준: 데이터 유효 범위 제한 [cite: 103, 104]
    if (dist_cm > 400) dist_cm = 400;
    if (dist_cm < 20) dist_cm = 20; // 최소 거리 20cm로 상향 (신뢰도 향상)

    float q_default[4] = {1.0, 0.0, 0.0, 0.0};

    // DISTANCE_SENSOR (ID 132) 메시지 팩 [cite: 98, 101]
    mavlink_msg_distance_sensor_pack(
      1, 191, &mav_msg,
      now,            // time_boot_ms
      20,             // min_distance (cm) 
      400,            // max_distance (cm) [cite: 104]
      dist_cm,        // current_distance (cm) [cite: 105]
      MAV_DISTANCE_SENSOR_LASER,
      i + 1,          // sensor_id (센서 구분)
      sensor_orientations[i], // 매핑된 방향 (0, 12, 4, 6) [cite: 107]
      5,              // covariance: 5 (교수님 권장치로 신뢰도 부여) 
      27.0, 27.0,     // FOV
      q_default,
      100             // signal_quality
    );

    uint16_t len = mavlink_msg_to_send_buffer(mav_buf, &mav_msg);
    Serial1.write(mav_buf, len);

    // 다음 센서로 인덱스 변경
    current_sensor_index = (current_sensor_index + 1) % N;
  }
}