// main.cpp - Firmware ESP32 cho de robot mecanum 4 banh.
//
// Nhiem vu:
//   - Nhan van toc goc dat cua 4 banh [rad/s] tu PC qua USB-serial (CMD_WHEEL_VEL).
//   - Doc 4 encoder bang PCNT, chay PID van toc 200 Hz, xuat PWM cho 4 DRV8874.
//   - Doc IMU WT901C qua UART2.
//   - Gui len PC: so xung encoder + van toc banh (100 Hz) va du lieu IMU (toi 100 Hz).
//   Odometry KHONG tinh o day: PC (mecanum_drive_controller + robot_localization) tinh.
//
// Phan chia task (deu tren core 1, core 0 trong vi khong dung WiFi):
//   controlTask (uu tien 5): chu ky 5 ms, encoder -> PID -> PWM, chuan bi StateMsg.
//   loop()      (uu tien 1): doc lenh tu PC, doc IMU, gui goi tin len PC.
#include <Arduino.h>

#include "base_controller.h"
#include "config.h"
#include "encoder_pcnt.h"
#include "mecanum_protocol.h"
#include "motor_drv8874.h"
#include "wt901.h"

static Drv8874 g_motor[4];      // theo dong co M1..M4
static PcntEncoder g_enc[4];    // theo dong co M1..M4
static BaseController g_ctrl;   // theo banh FL FR RL RR
static Wt901Parser g_imu;
static mproto::Parser g_rx;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;  // bao ve g_ctrl giua 2 task
static mproto::StateMsg g_state;        // anh chup moi nhat, duoc bao ve boi g_mux
static volatile bool g_state_ready = false;
static volatile bool g_reset_enc_req = false;

static uint32_t g_imu_baud = IMU_BAUD_PRIMARY;
static uint32_t g_imu_last_ms = 0;
static uint32_t g_imu_baud_try_ms = 0;

// ---------------------------------------------------------------- gui goi tin
static void sendFrame(uint8_t type, const void* payload, uint8_t len) {
  uint8_t buf[mproto::MAX_PAYLOAD + 6];
  uint32_t n = mproto::encode(type, payload, len, buf, sizeof(buf));
  // Neu bo dem TX day (PC khong doc), bo goi thay vi chan loop.
  if (n && Serial.availableForWrite() >= (int)n) Serial.write(buf, n);
}

static void sendInfo(uint32_t token) {
  mproto::InfoMsg m;
  m.token = token;
  m.protocol_version = mproto::PROTOCOL_VERSION;
  m.fw_build = FW_BUILD;
  m.counts_per_rev = COUNTS_PER_REV;
  sendFrame(mproto::MSG_INFO, &m, sizeof(m));
}

// ---------------------------------------------------------------- encoder theo banh
static void readWheelCounts(int32_t out[4]) {
  for (int w = 0; w < 4; ++w) {
    int32_t c = g_enc[WHEEL_MOTOR[w]].update();
    out[w] = ENC_INVERT[w] ? -c : c;
  }
}

// ---------------------------------------------------------------- task dieu khien
static void controlTask(void*) {
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t last_us = micros();
  uint32_t cycle = 0;
  int32_t counts[4];
  float duty[4];
  for (;;) {
    vTaskDelayUntil(&last_wake, period);
    uint32_t now_us = micros();
    float dt = (now_us - last_us) * 1e-6f;
    last_us = now_us;
    uint32_t now_ms = millis();

    if (g_reset_enc_req) {
      for (int m = 0; m < 4; ++m) g_enc[m].clear();
      readWheelCounts(counts);
      portENTER_CRITICAL(&g_mux);
      g_ctrl.rebase(counts, now_us);
      portEXIT_CRITICAL(&g_mux);
      g_reset_enc_req = false;
    }

    readWheelCounts(counts);
    bool imu_ok = (now_ms - g_imu_last_ms) < IMU_TIMEOUT_MS;

    portENTER_CRITICAL(&g_mux);
    g_ctrl.step(counts, now_us, now_ms, dt, duty);
    bool en = g_ctrl.enabled();
    if (++cycle % STATE_PERIOD_DIV == 0) {
      g_ctrl.fillState(g_state, imu_ok, now_ms);
      g_state_ready = true;
    }
    portEXIT_CRITICAL(&g_mux);

    digitalWrite(PIN_SLEEP, en ? HIGH : LOW);
    for (int w = 0; w < 4; ++w) g_motor[WHEEL_MOTOR[w]].set(duty[w]);
  }
}

// ---------------------------------------------------------------- IMU
static void imuBegin(uint32_t baud) {
  g_imu_baud = baud;
  Serial2.end();
  Serial2.begin(baud, SERIAL_8N1, PIN_IMU_RX, PIN_IMU_TX);
  g_imu_baud_try_ms = millis();
}

static void imuWrite(const uint8_t cmd[5], uint32_t wait_ms) {
  Serial2.write(cmd, 5);
  Serial2.flush();
  delay(wait_ms);
}

// Cau hinh WT901C: noi dung xuat (acc, gyro, angle, quaternion), 100 Hz, 115200, luu.
// Chi chay khi robot dung yen: loop() bi chan ~1 s (task dieu khien van chay, watchdog se ep 0).
static void imuSetup() {
  using namespace wt901cmd;
  imuWrite(UNLOCK, 50);
  imuWrite(CONTENT, 50);
  imuWrite(UNLOCK, 50);
  imuWrite(RATE_100, 50);
  imuWrite(UNLOCK, 50);
  imuWrite(SAVE, 200);
  imuWrite(UNLOCK, 50);
  imuWrite(BAUD_115200, 100);  // co hieu luc ngay -> doi ESP32 sang 115200 roi luu
  imuBegin(115200);
  delay(100);
  imuWrite(UNLOCK, 50);
  imuWrite(SAVE, 200);
}

static void pollImu() {
  bool fresh = false;
  while (Serial2.available()) {
    if (g_imu.feed((uint8_t)Serial2.read())) fresh = true;
  }
  uint32_t now = millis();
  if (fresh) {
    g_imu_last_ms = now;
    const Wt901Parser::Data& d = g_imu.data();
    mproto::ImuMsg m;
    m.t_us = micros();
    for (int i = 0; i < 4; ++i) m.q[i] = d.q[i];
    for (int i = 0; i < 3; ++i) { m.gyro[i] = d.gyro[i]; m.acc[i] = d.acc[i]; m.rpy[i] = d.rpy[i]; }
    sendFrame(mproto::MSG_IMU, &m, sizeof(m));
  }
  // Tu do baud: neu 1 s khong co goi hop le thi doi qua lai 115200 <-> 9600.
  if (now - g_imu_last_ms > 1000 && now - g_imu_baud_try_ms > 1000) {
    imuBegin(g_imu_baud == IMU_BAUD_PRIMARY ? IMU_BAUD_FALLBACK : IMU_BAUD_PRIMARY);
  }
}

// ---------------------------------------------------------------- lenh tu PC
static void handleFrame() {
  using namespace mproto;
  switch (g_rx.type()) {
    case CMD_WHEEL_VEL: {
      CmdWheelVel c;
      if (g_rx.get(c)) {
        uint32_t now = millis();
        portENTER_CRITICAL(&g_mux);
        g_ctrl.setTarget(c.w, now);
        portEXIT_CRITICAL(&g_mux);
      }
      break;
    }
    case CMD_ENABLE: {
      CmdEnable c;
      if (g_rx.get(c)) {
        portENTER_CRITICAL(&g_mux);
        g_ctrl.setEnabled(c.enable != 0);
        portEXIT_CRITICAL(&g_mux);
      }
      break;
    }
    case CMD_SET_PID: {
      CmdSetPid c;
      if (g_rx.get(c)) {
        PidGains g;
        g.kp = c.kp; g.ki = c.ki; g.kd = c.kd; g.kff = c.kff;
        g.max_duty = (c.max_duty > 0.f && c.max_duty <= 1.f) ? c.max_duty : PID_MAX_DUTY;
        portENTER_CRITICAL(&g_mux);
        g_ctrl.setGains(g);
        portEXIT_CRITICAL(&g_mux);
      }
      break;
    }
    case CMD_RESET_ENC: g_reset_enc_req = true; break;
    case CMD_IMU_SETUP: imuSetup(); break;
    case CMD_PING: {
      CmdPing c;
      if (g_rx.get(c)) sendInfo(c.token);
      break;
    }
    default: break;
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  // Tat driver truoc tien. GPIO12 la chan strapping (chon dien ap flash): luc reset no phai o muc 0.
  pinMode(PIN_SLEEP, OUTPUT);
  digitalWrite(PIN_SLEEP, LOW);
  if (PIN_LED >= 0) pinMode(PIN_LED, OUTPUT);

  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(2048);
  Serial.begin(PC_BAUD);

  for (int m = 0; m < 4; ++m) g_enc[m].begin((pcnt_unit_t)m, PIN_ENC_A[m], PIN_ENC_B[m]);
  for (int w = 0; w < 4; ++w) {
    uint8_t m = WHEEL_MOTOR[w];
    g_motor[m].begin(PIN_PWM[m], PIN_DIR[m], m, MOTOR_INVERT[w]);
  }

  BaseConfig cfg;
  cfg.counts_per_rev = COUNTS_PER_REV;
  cfg.max_wheel_rads = MAX_WHEEL_RADS;
  cfg.max_wheel_acc = MAX_WHEEL_ACC;
  cfg.cmd_timeout_ms = CMD_TIMEOUT_MS;
  cfg.stall_time_ms = STALL_TIME_MS;
  cfg.vel_alpha = VEL_ALPHA;
  PidGains g;
  g.kp = PID_KP; g.ki = PID_KI; g.kd = PID_KD; g.kff = PID_KFF; g.max_duty = PID_MAX_DUTY;
  int32_t counts[4];
  readWheelCounts(counts);
  g_ctrl.init(cfg, g, counts, micros());

  imuBegin(IMU_BAUD_PRIMARY);
  sendInfo(0);

  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 5, nullptr, 1);
}

void loop() {
  // 1. Lenh tu PC
  while (Serial.available()) {
    if (g_rx.feed((uint8_t)Serial.read())) handleFrame();
  }
  // 2. IMU
  pollImu();
  // 3. Trang thai banh
  if (g_state_ready) {
    mproto::StateMsg s;
    portENTER_CRITICAL(&g_mux);
    s = g_state;
    g_state_ready = false;
    portEXIT_CRITICAL(&g_mux);
    sendFrame(mproto::MSG_STATE, &s, sizeof(s));
  }
  // 4. LED: sang = driver bat, nhap nhay = watchdog / chua co lenh
  if (PIN_LED >= 0) {
    bool en = (g_state.flags & mproto::FLAG_ENABLED) != 0;
    bool wd = (g_state.flags & mproto::FLAG_WATCHDOG) != 0;
    digitalWrite(PIN_LED, en && !wd ? HIGH : ((millis() / 250) & 1));
  }
  delay(1);
}
