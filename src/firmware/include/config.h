// config.h - Cau hinh phan cung. Sua o day khi doi mach / doi dong co / doi banh.
#pragma once
#include <stdint.h>

#define FW_BUILD 1

// ---------------- Giao tiep PC (USB Type-C -> chip USB-UART -> UART0) ----------------
#define PC_BAUD 921600           // phai trung voi tham so "baud" trong URDF ros2_control
#define STATE_PERIOD_DIV 2       // gui StateMsg moi 2 chu ky dieu khien -> 100 Hz
#define CMD_TIMEOUT_MS 300       // qua thoi gian nay khong co CMD_WHEEL_VEL -> ep van toc ve 0

// ---------------- Vong dieu khien ----------------
#define CONTROL_HZ 200           // 5 ms
#define VEL_WINDOW 4             // so mau trong cua so uoc luong van toc (4 x 5 ms = 20 ms)
#define VEL_ALPHA 0.5f           // loc EMA van toc (1 = khong loc)
#define MAX_WHEEL_RADS 13.0f     // gioi han lenh |w| [rad/s]. JGA25 130 rpm = 13.6 rad/s khong tai
#define MAX_WHEEL_ACC 40.0f      // gioi han gia toc dat [rad/s^2] (0 = tat)
#define STALL_TIME_MS 1000       // duty max ma |w| < 0.3 rad/s qua thoi gian nay -> co FLAG_STALL

// ---------------- Dong co + encoder ----------------
// JGA25-370, encoder Hall 11 xung/vong truc dong co, dem x4.
// Ly thuyet 46.8:1 -> 2059.2. Do tren robot 2026-12-10 (quay tay 10 vong):
//   FR 19761, FL 19752 -> ~1976 xung / vong banh (khop ty so ~1:45 = 1980).
#define COUNTS_PER_REV 1976.0f

// PID mac dinh (PC co the ghi de bang CMD_SET_PID). Xem docs/BRINGUP.md de chinh.
#define PID_KP 0.02f
#define PID_KI 0.15f
#define PID_KD 0.0f
#define PID_KFF 0.045f
// Dong co 12 V cap thang tu pin 5S (18 V danh dinh, 21 V day) -> gioi han duty 0.57.
// Neu cap dong co qua buck 12 V thi dat 1.0 (va tang PID_KFF len ~0.075).
#define PID_MAX_DUTY 0.57f

// ---------------- Chan (theo bang chan tren mach) ----------------
// Motor M1..M4: DRV8874 o che do PH/EN (PMODE = GND): EN = PWM, PH = DIR.
static const uint8_t PIN_PWM[4] = {16, 5, 32, 27};   // M1 M2 M3 M4
static const uint8_t PIN_DIR[4] = {17, 18, 33, 14};
static const uint8_t PIN_SLEEP = 12;                 // nSLEEP chung 4 driver. CHU Y: GPIO12 la chan strapping!
// Encoder A/B. 34, 35, 36, 39 la input-only, KHONG co pull-up noi -> can tro keo len 3.3 V ngoai
// (encoder JGA25 thuong da co san tro tren board encoder; kiem tra lai).
static const uint8_t PIN_ENC_A[4] = {34, 36, 26, 13};
static const uint8_t PIN_ENC_B[4] = {35, 39, 25, 15};

#define PWM_FREQ_HZ 20000        // 20 kHz: ngoai nguong nghe
#define PWM_BITS 10              // 0..1023

// ---------------- IMU WT901C (TTL) tren UART2 ----------------
// Chan con trong tren mach: chon RX2 = GPIO19, TX2 = GPIO23 (GPIO21/22 de danh cho I2C sau nay).
// Noi: WT901C TX -> GPIO19, WT901C RX -> GPIO23, VCC -> 5 V (hoac 3.3 V), GND -> GND.
#define PIN_IMU_RX 19
#define PIN_IMU_TX 23
#define IMU_BAUD_PRIMARY 115200  // sau khi chay CMD_IMU_SETUP
#define IMU_BAUD_FALLBACK 9600   // mac dinh xuat xuong cua WT901C
#define IMU_TIMEOUT_MS 200

#define PIN_LED 2                // LED tren board dev (neu co). -1 de tat.

// ---------------- Anh xa banh -> dong co ----------------
// Thu tu banh trong giao thuc: 0 = FL, 1 = FR, 2 = RL, 3 = RR.
// WHEEL_MOTOR[i] = chi so dong co (0 = M1 .. 3 = M4) gan vao banh i.  >>> KIEM TRA TREN ROBOT <<<
static const uint8_t WHEEL_MOTOR[4] = {0, 1, 2, 3};
// Dao chieu: true neu lenh duong lam banh quay LUI (thuong la ben phai vi dong co lap doi xung).
// Do tren robot 2026-12-10: FR, RL dung; RR quay lui -> dao. FL: xem lai sau khi thay encoder.
static const bool MOTOR_INVERT[4] = {false, true, false, false};  // theo banh FL FR RL RR
// Dao chieu encoder: true neu banh lan TIEN ma so xung GIAM.
// Do tren robot 2026-12-10: FL, FR, RL, RR deu dem nguoc -> dao.
static const bool ENC_INVERT[4] = {true, false, true, false};    // theo banh FL FR RL RR
