/*
 * WILLY WONKA - ESP32 Automated Dashboard Controller (No Manual Control)
 *
 *   Servos : 5 hobby servos on distinct GPIOs via LEDC PWM (50 Hz)
 *            G_ROT: 0 deg = OPEN, 180 deg = CLOSE
 *            G_JAW: 180 deg = OPEN, 0 deg = CLOSE
 *   Rail   : L298N + DC motor + quadrature encoder, closed-loop PID
 *   Link   : BLE UART (WILLY_WONKA) + USB Serial (115200 baud)
 *
 *   FIX: the rail setpoint is now slewed toward the target at
 *        RAIL_MAX_SPEED_MM_S, so the follow-error check measures tracking
 *        error instead of the commanded distance (no more instant RAIL_RUNAWAY).
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include "driver/gpio.h"
#include "esp_system.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace Config {

constexpr int LED_PIN = 12;

// Link selection. Both links are always listening for commands:
//   - USB serial (115200, newline-terminated) always works
//   - BLE works only if ENABLE_BLE is true. Set it to false to switch the radio off
//     completely (useful if BLE current bursts are browning out the board on USB power).
// Replies (OK/ERR lines) and the 5 Hz RAIL telemetry are printed to USB serial when USB_REPLIES
// is true, so the dashboard in "USB Serial" mode sees the same lines it gets over BLE.
constexpr bool ENABLE_BLE  = true;
constexpr bool USB_REPLIES = true;

constexpr char DEVICE_NAME[]  = "WILLY_WONKA";
constexpr char SERVICE_UUID[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char RX_CHAR_UUID[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char TX_CHAR_UUID[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
constexpr size_t MAX_COMMAND_LENGTH = 160;

// Servos (output-capable GPIOs, no collisions with motor or encoder)
constexpr int SERVO_PIN_BASE  = 33;
constexpr int SERVO_PIN_ARM1  = 22;
constexpr int SERVO_PIN_ARM2  = 23;
constexpr int SERVO_PIN_G_ROT = 14;
constexpr int SERVO_PIN_G_JAW = 13;
constexpr bool SERVO_BASE_INVERT = true;

constexpr uint32_t SERVO_PWM_HZ    = 50;
constexpr uint8_t  SERVO_PWM_BITS  = 14;
constexpr uint16_t SERVO_MIN_US    = 500;
constexpr uint16_t SERVO_MAX_US    = 2500;
constexpr float    SERVO_RANGE_DEG = 180.0f;

// Separate LEDC timers: motor (10 kHz) on ch 0, servos (50 Hz) on ch 2..6
constexpr int MOTOR_LEDC_CH  = 0;
constexpr int SERVO_LEDC_CH0 = 2;

// L298N motor driver
constexpr int MOTOR_ENA = 25;
constexpr int MOTOR_IN1 = 26;
constexpr int MOTOR_IN2 = 27;
constexpr uint32_t MOTOR_PWM_HZ = 10000;
constexpr uint8_t  MOTOR_PWM_BITS = 10;
constexpr bool MOTOR_INVERT = true;

// Quadrature encoder (x4 ISR)
constexpr int ENC_A = 35;
constexpr int ENC_B = 32;
constexpr bool ENC_INVERT = true;

// Rail geometry & PID
constexpr float COUNTS_PER_MM  = 18.75f;
constexpr float RAIL_LENGTH_MM = 835.0f;   // matches ik.py RAIL_D (83.5 cm)
constexpr uint32_t RAIL_PERIOD_MS = 10;    // 100 Hz control loop

constexpr float    RAIL_MAX_SPEED_MM_S = 100.0f;  // setpoint ramp (same as the working version)
constexpr int      RAIL_MIN_DUTY       = 200;     // breakaway power (0..1000): small errors still get enough to move; lower if it buzzes at the target
constexpr uint32_t JOG_TIMEOUT_MS      = 300;     // dashboard re-sends RAIL_JOG every 100 ms; stop if it goes quiet

constexpr int      HOME_DUTY         = 1000;
constexpr int32_t  HOME_STALL_COUNTS = 5;
constexpr uint32_t HOME_STALL_MS     = 400;
constexpr uint32_t HOME_TIMEOUT_MS   = 20000;

constexpr float    MAX_FOLLOW_ERR_MM = 40.0f;
constexpr float    LIMIT_MARGIN_MM   = 30.0f;
constexpr int      TEST_DUTY         = 1000;
constexpr uint32_t TEST_MS           = 250;
constexpr int32_t  TEST_MIN_COUNTS   = 10;
constexpr int      DIR_CHECK_DUTY    = 250;
constexpr float    DIR_WRONG_MM      = 8.0f;
constexpr bool     DEBUG_RAIL        = true;

// Coupled gripper sweep (G_ROT & G_JAW across 0..180 deg at a fixed speed)
constexpr uint32_t GRIPPER_TICK_MS    = 20;
constexpr float    GRIPPER_STEP_SCALE = 0.4f;
constexpr float    GRIPPER_ROT_OPEN   = 0.0f;
constexpr float    GRIPPER_ROT_CLOSE  = 180.0f;
constexpr float    GRIPPER_JAW_OPEN   = 180.0f;
constexpr float    GRIPPER_JAW_CLOSE  = 0.0f;

} // namespace Config

static float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

void sendBLEMessage(const String& message);

// ============================================================
// Servos & Coupled Gripper
// ============================================================
struct ServoDef {
    const char* name;
    int         pin;
};

const ServoDef SERVOS[] = {
    { "BASE",  Config::SERVO_PIN_BASE  },
    { "ARM1",  Config::SERVO_PIN_ARM1  },
    { "ARM2",  Config::SERVO_PIN_ARM2  },
    { "G_ROT", Config::SERVO_PIN_G_ROT },
    { "G_JAW", Config::SERVO_PIN_G_JAW },
};
constexpr size_t NUM_SERVOS = sizeof(SERVOS) / sizeof(SERVOS[0]);
constexpr size_t IDX_GROT = 3;
constexpr size_t IDX_GJAW = 4;

float servoCur[NUM_SERVOS];
float servoTgt[NUM_SERVOS];
bool  servoKnown[NUM_SERVOS];
bool  directStreamMode = true;   // always immediate for dashboard trajectory streaming

struct GripperCtl {
    bool     active    = false;
    bool     opening   = true;
    float    rot_deg   = Config::GRIPPER_ROT_OPEN;
    float    jaw_deg   = Config::GRIPPER_JAW_OPEN;
    float    rot_tgt   = Config::GRIPPER_ROT_OPEN;
    float    jaw_tgt   = Config::GRIPPER_JAW_OPEN;
    uint8_t  speed     = 5;       // 1..10 fixed sweep speed
    uint32_t last_tick = 0;
} gripper;

uint32_t servoUsToDuty(float us) {
    const float periodUs = 1000000.0f / (float)Config::SERVO_PWM_HZ;
    const float maxDuty  = (float)((1u << Config::SERVO_PWM_BITS) - 1);
    return (uint32_t)(us / periodUs * (maxDuty + 1.0f) + 0.5f);
}

void servoWriteAngle(size_t i, float angle) {
    angle = clampf(angle, 0.0f, Config::SERVO_RANGE_DEG);
    float span = (float)(Config::SERVO_MAX_US - Config::SERVO_MIN_US);
    float us   = (float)Config::SERVO_MIN_US + span * angle / Config::SERVO_RANGE_DEG;
    ledcWrite(SERVOS[i].pin, servoUsToDuty(us));
}

void syncGripperServoState() {
    servoTgt[IDX_GROT]   = gripper.rot_tgt;
    servoTgt[IDX_GJAW]   = gripper.jaw_tgt;
    servoCur[IDX_GROT]   = gripper.rot_deg;
    servoCur[IDX_GJAW]   = gripper.jaw_deg;
    servoKnown[IDX_GROT] = true;
    servoKnown[IDX_GJAW] = true;
    servoWriteAngle(IDX_GROT, gripper.rot_deg);
    servoWriteAngle(IDX_GJAW, gripper.jaw_deg);
}

void gripperOpen() {
    if (!servoKnown[IDX_GROT]) gripper.rot_deg = Config::GRIPPER_ROT_CLOSE;
    if (!servoKnown[IDX_GJAW]) gripper.jaw_deg = Config::GRIPPER_JAW_CLOSE;
    gripper.opening   = true;
    gripper.rot_tgt   = Config::GRIPPER_ROT_OPEN;
    gripper.jaw_tgt   = Config::GRIPPER_JAW_OPEN;
    gripper.active    = true;
    gripper.last_tick = millis();
    syncGripperServoState();
}

void gripperClose() {
    if (!servoKnown[IDX_GROT]) gripper.rot_deg = Config::GRIPPER_ROT_OPEN;
    if (!servoKnown[IDX_GJAW]) gripper.jaw_deg = Config::GRIPPER_JAW_OPEN;
    gripper.opening   = false;
    gripper.rot_tgt   = Config::GRIPPER_ROT_CLOSE;
    gripper.jaw_tgt   = Config::GRIPPER_JAW_CLOSE;
    gripper.active    = true;
    gripper.last_tick = millis();
    syncGripperServoState();
}

void gripperUpdate() {
    if (!gripper.active) return;
    uint32_t now = millis();
    if (now - gripper.last_tick < Config::GRIPPER_TICK_MS) return;
    gripper.last_tick = now;

    float step = (float)gripper.speed * Config::GRIPPER_STEP_SCALE;

    float rotDiff = gripper.rot_tgt - gripper.rot_deg;
    if (fabsf(rotDiff) <= step) gripper.rot_deg = gripper.rot_tgt;
    else gripper.rot_deg += (rotDiff > 0.0f ? step : -step);

    float jawDiff = gripper.jaw_tgt - gripper.jaw_deg;
    if (fabsf(jawDiff) <= step) gripper.jaw_deg = gripper.jaw_tgt;
    else gripper.jaw_deg += (jawDiff > 0.0f ? step : -step);

    syncGripperServoState();

    if (gripper.rot_deg == gripper.rot_tgt && gripper.jaw_deg == gripper.jaw_tgt) {
        gripper.active = false;
        sendBLEMessage(gripper.opening ? "OK GRIPPER_OPEN\n" : "OK GRIPPER_CLOSE\n");
    }
}

void servosInit() {
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoCur[i]   = 90.0f;
        servoTgt[i]   = 90.0f;
        servoKnown[i] = false;
        ledcAttachChannel(SERVOS[i].pin, Config::SERVO_PWM_HZ, Config::SERVO_PWM_BITS,
                          Config::SERVO_LEDC_CH0 + (int)i);
        ledcWrite(SERVOS[i].pin, 0);
    }
}

void servoSetTarget(size_t i, float angle) {
    if ((i == IDX_GROT || i == IDX_GJAW) && gripper.active) return;
    if (i == 0 && Config::SERVO_BASE_INVERT) {
        angle = 180.0f - angle;
    }
    angle = clampf(angle, 0.0f, Config::SERVO_RANGE_DEG);
    servoTgt[i]   = angle;
    servoCur[i]   = angle;
    servoKnown[i] = true;
    if (i == IDX_GROT) { gripper.rot_tgt = angle; gripper.rot_deg = angle; }
    if (i == IDX_GJAW) { gripper.jaw_tgt = angle; gripper.jaw_deg = angle; }
    servoWriteAngle(i, angle);
}

void servosFreeze() {
    gripper.active  = false;
    gripper.rot_tgt = gripper.rot_deg;
    gripper.jaw_tgt = gripper.jaw_deg;
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoTgt[i] = servoCur[i];
    }
}

// ============================================================
// Quadrature Encoder & L298N Rail PID
// ============================================================
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t encCount  = 0;
volatile uint8_t encPrev   = 0;
volatile bool    encInvert = Config::ENC_INVERT;

const int8_t QUAD_TABLE[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

void IRAM_ATTR encISR() {
    portENTER_CRITICAL_ISR(&encMux);
    uint8_t state = (uint8_t)((gpio_get_level((gpio_num_t)Config::ENC_A) << 1) |
                              gpio_get_level((gpio_num_t)Config::ENC_B));
    int8_t step = QUAD_TABLE[(encPrev << 2) | state];
    encPrev = state;
    encCount += encInvert ? -step : step;
    portEXIT_CRITICAL_ISR(&encMux);
}

int32_t railCounts() {
    portENTER_CRITICAL(&encMux);
    int32_t c = encCount;
    portEXIT_CRITICAL(&encMux);
    return c;
}

float railPosMm() {
    return (float)railCounts() / Config::COUNTS_PER_MM;
}

void railZeroEncoder() {
    portENTER_CRITICAL(&encMux);
    encCount = 0;
    portEXIT_CRITICAL(&encMux);
}

constexpr int DUTY_MAX = 1000;

void motorSetPwm(uint32_t duty_abs) {
    if (duty_abs > (uint32_t)DUTY_MAX) duty_abs = DUTY_MAX;
    uint32_t raw = duty_abs * ((1u << Config::MOTOR_PWM_BITS) - 1) / DUTY_MAX;
    ledcWrite(Config::MOTOR_ENA, raw);
}

void motorDrive(int duty) {
    duty = (int)clampf((float)duty, -DUTY_MAX, DUTY_MAX);
    int dir = (duty > 0) ? 1 : (duty < 0 ? -1 : 0);
    if (Config::MOTOR_INVERT) dir = -dir;
    digitalWrite(Config::MOTOR_IN1, dir > 0);
    digitalWrite(Config::MOTOR_IN2, dir < 0);
    motorSetPwm((uint32_t)abs(duty));
}

void motorCoast() {
    digitalWrite(Config::MOTOR_IN1, LOW);
    digitalWrite(Config::MOTOR_IN2, LOW);
    motorSetPwm(0);
}

void motorBrake() {
    digitalWrite(Config::MOTOR_IN1, HIGH);
    digitalWrite(Config::MOTOR_IN2, HIGH);
    motorSetPwm(DUTY_MAX);
}

struct RailCtl {
    float kp = 20.0f, ki = 10.0f, kd = 0.5f;
    float tolerance_mm   = 0.5f;
    int   max_duty       = 800;
    int   stall_duty     = 400;
    uint32_t stall_timeout_ms = 1500;

    float target_mm   = 0.0f;
    float setpoint_mm = 0.0f;
    float integral    = 0.0f;
    float prev_err    = 0.0f;

    bool     enabled = false;
    bool     fault   = false;
    int      fault_code = 0;   // 1=RUNAWAY 2=WRONG_DIR 3=STALL 4=HOME_TIMEOUT
    uint32_t last_ms = 0;
    uint32_t stall_start_ms = 0;
    float    stall_pos = 0.0f;

    bool     homing = false;
    uint32_t home_start_ms = 0;
    uint32_t home_move_ms  = 0;
    int32_t  home_ref_counts = 0;

    bool     testing = false;
    uint32_t test_start_ms = 0;
    int32_t  test_ref_counts = 0;

    bool     jogging = false;
    int      jog_duty = 0;
    uint32_t jog_last_ms = 0;

    int      dir_sign = 0;
    float    dir_ref_pos = 0.0f;
    uint32_t dbg_ms = 0;
} rail;

void railStop() {
    rail.jogging  = false;
    rail.testing  = false;
    rail.homing   = false;
    rail.enabled  = false;
    rail.integral = 0.0f;
    motorCoast();
    float p = railPosMm();
    rail.target_mm = rail.setpoint_mm = p;
}

void railSetTarget(float mm) {
    if (rail.testing || rail.jogging || rail.homing) motorCoast();   // end open-loop motion cleanly
    rail.dir_sign  = 0;
    rail.testing   = false;
    rail.jogging   = false;
    rail.homing    = false;
    // starting from rest (or after a fault): begin the ramp at the real position, not a stale setpoint
    if (!rail.enabled || rail.fault) rail.setpoint_mm = railPosMm();
    rail.target_mm = clampf(mm, 0.0f, Config::RAIL_LENGTH_MM);
    rail.enabled   = true;
    rail.fault     = false;
    rail.integral  = 0.0f;
    rail.prev_err  = 0.0f;
    rail.stall_start_ms = 0;
}

void railZero() {
    railZeroEncoder();
    rail.target_mm   = 0.0f;
    rail.setpoint_mm = 0.0f;
    rail.integral    = 0.0f;
    rail.prev_err    = 0.0f;
    rail.fault       = false;
}

void railHome() {
    rail.enabled  = false;
    rail.testing  = false;
    rail.fault    = false;
    rail.integral = 0.0f;
    rail.homing   = true;
    rail.home_start_ms = rail.home_move_ms = millis();
    rail.home_ref_counts = railCounts();
    motorDrive(-Config::HOME_DUTY);
}

void railHomeUpdate(uint32_t now) {
    int32_t c = railCounts();
    if (abs(c - rail.home_ref_counts) > Config::HOME_STALL_COUNTS) {
        rail.home_ref_counts = c;
        rail.home_move_ms = now;
    } else if (now - rail.home_move_ms > Config::HOME_STALL_MS) {
        rail.homing = false;
        motorCoast();
        railZero();
        sendBLEMessage("OK RAIL_HOME\n");
        return;
    }
    if (now - rail.home_start_ms > Config::HOME_TIMEOUT_MS) {
        rail.homing = false;
        motorCoast();
        rail.fault = true; rail.fault_code = 4;
        sendBLEMessage("ERR HOME_TIMEOUT\n");
    }
}

void railTestStart() {
    rail.enabled  = false;
    rail.homing   = false;
    rail.fault    = false;
    rail.integral = 0.0f;
    rail.testing  = true;
    rail.test_start_ms   = millis();
    rail.test_ref_counts = railCounts();
    motorDrive(Config::TEST_DUTY);
}

void railTestUpdate(uint32_t now) {
    if (now - rail.test_start_ms < Config::TEST_MS) return;
    rail.testing = false;
    motorCoast();
    int32_t delta = railCounts() - rail.test_ref_counts;
    char msg[48];
    if (abs(delta) < Config::TEST_MIN_COUNTS) {
        snprintf(msg, sizeof msg, "ERR TEST_NO_MOVE counts=%ld\n", (long)delta);
    } else if (delta > 0) {
        snprintf(msg, sizeof msg, "OK TEST_DIR_OK counts=%ld\n", (long)delta);
    } else {
        encInvert = !encInvert;
        railZero();
        snprintf(msg, sizeof msg, "OK TEST_FLIPPED ENC_INVERT=%s\n", encInvert ? "true" : "false");
    }
    sendBLEMessage(String(msg));
}

// Open-loop jog: call repeatedly while a button is held; stops by itself if the calls stop.
void railJog(int duty) {
    if (duty == 0) { railStop(); return; }
    rail.enabled  = false;
    rail.testing  = false;
    rail.homing   = false;
    rail.fault    = false;
    rail.integral = 0.0f;
    rail.jogging  = true;
    rail.jog_duty = duty;
    rail.jog_last_ms = millis();
    motorDrive(duty);
}

void railUpdate() {
    uint32_t now = millis();
    if (now - rail.last_ms < Config::RAIL_PERIOD_MS) return;
    float dt = (float)(now - rail.last_ms) / 1000.0f;
    rail.last_ms = now;

    if (rail.jogging) {
        if (Config::DEBUG_RAIL && now - rail.dbg_ms >= 200) {
            rail.dbg_ms = now;
            Serial.printf("[RAIL] jog counts=%ld pos=%.1fmm\n", (long)railCounts(), railPosMm());
        }
        // signed compare: the BLE task can update jog_last_ms after 'now' was read
        if ((int32_t)(now - rail.jog_last_ms) > (int32_t)Config::JOG_TIMEOUT_MS) { railStop(); return; }   // deadman
        motorDrive(rail.jog_duty);   // keep re-asserting the drive every tick
        return;
    }
    if (rail.homing) { railHomeUpdate(now); return; }
    if (rail.testing) { railTestUpdate(now); return; }
    if (!rail.enabled || rail.fault) return;

    float pos = railPosMm();

    // Slew the setpoint toward the target (trapezoid-free ramp)
    float stepMax = Config::RAIL_MAX_SPEED_MM_S * dt;
    rail.setpoint_mm += clampf(rail.target_mm - rail.setpoint_mm, -stepMax, stepMax);

    // Follow-error check now measures tracking error, not commanded distance
    if (fabsf(rail.setpoint_mm - pos) > Config::MAX_FOLLOW_ERR_MM ||
        pos < -Config::LIMIT_MARGIN_MM ||
        pos > Config::RAIL_LENGTH_MM + Config::LIMIT_MARGIN_MM) {
        rail.fault = true; rail.fault_code = 1;
        motorCoast();
        Serial.printf("[RAIL] RUNAWAY pos=%.1f sp=%.1f tgt=%.1f counts=%ld\n", pos, rail.setpoint_mm, rail.target_mm, (long)railCounts());
        sendBLEMessage("ERR RAIL_RUNAWAY\n");
        return;
    }

    if (fabsf(rail.target_mm - pos) <= rail.tolerance_mm &&
        fabsf(rail.target_mm - rail.setpoint_mm) < 0.001f) {
        rail.integral = 0.0f;
        rail.stall_start_ms = 0;
        motorBrake();
        return;
    }

    float err = rail.setpoint_mm - pos;
    rail.integral += err * dt;
    if (rail.ki > 0.0f) {
        float lim = (float)rail.max_duty / rail.ki;
        rail.integral = clampf(rail.integral, -lim, lim);
    }

    float deriv = (err - rail.prev_err) / dt;
    rail.prev_err = err;

    float out = rail.kp * err + rail.ki * rail.integral + rail.kd * deriv;
    out = clampf(out, -(float)rail.max_duty, (float)rail.max_duty);

    // Static-friction compensation: small errors (e.g. streamed 1 mm steps) would
    // otherwise give a duty too low to turn the motor at all.
    if (Config::RAIL_MIN_DUTY > 0 && fabsf(out) > 0.0f && fabsf(out) < (float)Config::RAIL_MIN_DUTY)
        out = (out >= 0.0f) ? (float)Config::RAIL_MIN_DUTY : -(float)Config::RAIL_MIN_DUTY;

    if (fabsf(out) >= (float)Config::DIR_CHECK_DUTY) {
        int sgn = (out > 0.0f) ? 1 : -1;
        if (rail.dir_sign != sgn) {
            rail.dir_sign = sgn;
            rail.dir_ref_pos = pos;
        } else {
            float moved = (pos - rail.dir_ref_pos) * (float)sgn;
            if (moved > Config::DIR_WRONG_MM) {
                rail.dir_ref_pos = pos;
            } else if (moved < -Config::DIR_WRONG_MM) {
                rail.fault = true; rail.fault_code = 2;
                motorCoast();
                sendBLEMessage("ERR RAIL_WRONG_DIR\n");
                return;
            }
        }
    } else {
        rail.dir_sign = 0;
    }

    if (Config::DEBUG_RAIL && now - rail.dbg_ms >= 200) {
        rail.dbg_ms = now;
        Serial.printf("[RAIL] pos=%.1f sp=%.1f tgt=%.1f out=%d counts=%ld\n",
                      pos, rail.setpoint_mm, rail.target_mm, (int)out, (long)railCounts());
    }

    if (fabsf(out) >= (float)rail.stall_duty) {
        if (rail.stall_start_ms == 0) {
            rail.stall_start_ms = now;
            rail.stall_pos = pos;
        } else if (fabsf(pos - rail.stall_pos) > 0.5f) {
            rail.stall_start_ms = now;
            rail.stall_pos = pos;
        } else if (now - rail.stall_start_ms > rail.stall_timeout_ms) {
            rail.fault = true; rail.fault_code = 3;
            motorCoast();
            Serial.printf("[RAIL] STALL pos=%.1f sp=%.1f tgt=%.1f out=%d counts=%ld\n", pos, rail.setpoint_mm, rail.target_mm, (int)out, (long)railCounts());
            sendBLEMessage("ERR RAIL_STALL\n");
            return;
        }
    } else {
        rail.stall_start_ms = 0;
    }

    motorDrive((int)out);
}

// ============================================================
// BLE & Command Parser
// ============================================================
NimBLECharacteristic* txCharacteristic = nullptr;
volatile bool bleConnected = false;

void sendBLEMessage(const String& message) {
    if (Config::USB_REPLIES) Serial.print(message);   // same reply to the USB serial link
    if (!bleConnected || txCharacteristic == nullptr) return;
    txCharacteristic->setValue(message.c_str());
    txCharacteristic->notify();
}

void handleToken(const String& rawTok) {
    String tok = rawTok;
    tok.trim();
    if (tok.length() == 0) return;

    int colon = tok.indexOf(':');
    String name = (colon < 0) ? tok : tok.substring(0, colon);
    name.trim();
    String arg = (colon < 0) ? "" : tok.substring(colon + 1);
    arg.trim();
    float value = arg.toFloat();

    if (name == "STOP" || name == "ESTOP") {
        servosFreeze();
        railStop();
        sendBLEMessage("OK STOP\n");
        return;
    }
    if (name == "PING") {                 // PING:1 = silent keepalive from the dashboard
        if (arg != "1") sendBLEMessage("PONG ESP32\n");
        return;
    }
    if (name == "DIRECT") {
        directStreamMode = (arg == "1" || arg == "TRUE" || arg == "ON" || value > 0.5f);
        sendBLEMessage(directStreamMode ? "OK DIRECT_ON\n" : "OK DIRECT_OFF\n");
        return;
    }
    if (name == "GRIPPER" || name == "JAW") {
        if (arg == "OPEN" || arg == "1") gripperOpen();
        else if (arg == "CLOSE" || arg == "0") gripperClose();
        else sendBLEMessage("ERR BAD_GRIPPER_ARG\n");
        return;
    }
    if (name == "GRIPPER_SPD") {
        gripper.speed = (uint8_t)clampf(value, 1.0f, 10.0f);
        sendBLEMessage("OK GRIPPER_SPD\n");
        return;
    }
    if (name == "RAIL") {
        if (rail.testing) { sendBLEMessage("ERR BUSY_TEST\n"); return; }
        railSetTarget(value * 10.0f);   // RAIL:<cm>
        return;
    }
    if (name == "RAIL_SPD") {
        rail.max_duty = (int)clampf(value * DUTY_MAX / 255.0f, 1.0f, DUTY_MAX);
        return;
    }
    if (name == "RAIL_JOG") {
        Serial.printf("[JOG] cmd=%s\n", arg.c_str());            // RAIL_JOG:<-255..255>, open-loop, hold to move
        railJog((int)clampf(value * DUTY_MAX / 255.0f, -DUTY_MAX, DUTY_MAX));
        return;
    }
    if (name == "RAIL_ZERO") {
        railZero();
        sendBLEMessage("OK RAIL_ZERO\n");
        return;
    }
    if (name == "RAIL_HOME") {
        railHome();
        sendBLEMessage("OK RAIL_HOME_START\n");
        return;
    }
    if (name == "RAIL_TEST") {
        railTestStart();
        sendBLEMessage("OK TEST_START\n");
        return;
    }
    if (name == "RAIL_COUNTS") {
        char m[32];
        snprintf(m, sizeof m, "COUNTS %ld\n", (long)railCounts());
        sendBLEMessage(String(m));
        return;
    }

    for (size_t i = 0; i < NUM_SERVOS; i++) {
        if (name == SERVOS[i].name) {
            servoSetTarget(i, value);
            return;
        }
    }

    sendBLEMessage("ERR UNKNOWN_CMD " + name + "\n");
}

void handleLine(const String& line) {
    int start = 0;
    while (start < (int)line.length()) {
        int comma = line.indexOf(',', start);
        if (comma < 0) {
            handleToken(line.substring(start));
            break;
        }
        handleToken(line.substring(start, comma));
        start = comma + 1;
    }
}

char   bleBuf[Config::MAX_COMMAND_LENGTH];
size_t bleLen = 0;

class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* server, NimBLEConnInfo& connectionInfo) override {
        bleConnected = true;
        Serial.println("[BLE] Client connected");
    }
    void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connectionInfo, int reason) override {
        bleConnected = false;
        bleLen = 0;
        Serial.println("[BLE] Client disconnected");
        NimBLEDevice::startAdvertising();
    }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& connectionInfo) override {
        std::string value = characteristic->getValue();
        for (char c : value) {
            if (c == '\n') {
                bleBuf[bleLen] = '\0';
                String line(bleBuf);
                line.trim();
                line.toUpperCase();
                bleLen = 0;
                handleLine(line);
            } else if (c != '\r') {
                if (bleLen < Config::MAX_COMMAND_LENGTH - 1) bleBuf[bleLen++] = c;
                else { bleLen = 0; sendBLEMessage("ERR COMMAND_TOO_LONG\n"); }
            }
        }
    }
};

// USB link counts as connected while bytes keep arriving (the dashboard sends a keepalive every 2 s)
uint32_t usbLastRx = 0;
bool usbLinked() { return usbLastRx != 0 && (millis() - usbLastRx) < 5000; }

void pollUSBSerial() {
    static char usbBuf[Config::MAX_COMMAND_LENGTH];
    static size_t usbLen = 0;
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        usbLastRx = millis();
        if (c == '\n') {
            usbBuf[usbLen] = '\0';
            String line(usbBuf);
            line.trim();
            line.toUpperCase();
            usbLen = 0;
            handleLine(line);
        } else if (c != '\r') {
            if (usbLen < Config::MAX_COMMAND_LENGTH - 1) usbBuf[usbLen++] = c;
            else usbLen = 0;
        }
    }
}

void initializeBLE() {
    NimBLEDevice::init(Config::DEVICE_NAME);
    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());
    NimBLEService* service = server->createService(Config::SERVICE_UUID);
    NimBLECharacteristic* rxCharacteristic = service->createCharacteristic(
        Config::RX_CHAR_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    rxCharacteristic->setCallbacks(new CommandCallbacks());
    txCharacteristic = service->createCharacteristic(
        Config::TX_CHAR_UUID,
        NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ
    );
    service->start();
    NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
    advertising->addServiceUUID(Config::SERVICE_UUID);
    advertising->start();
    Serial.printf("[BLE] Advertising as %s\n", Config::DEVICE_NAME);
}

unsigned long lastBlink     = 0;
bool          ledState      = false;
uint32_t      lastTelemetry = 0;

void setup() {
    Serial.begin(115200);
    Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());   // 1=power-on 3=software 4=panic 5-7=watchdog 9=brownout
    pinMode(Config::LED_PIN, OUTPUT);
    digitalWrite(Config::LED_PIN, LOW);

    servosInit();

    pinMode(Config::MOTOR_IN1, OUTPUT);
    pinMode(Config::MOTOR_IN2, OUTPUT);
    ledcAttachChannel(Config::MOTOR_ENA, Config::MOTOR_PWM_HZ, Config::MOTOR_PWM_BITS,
                      Config::MOTOR_LEDC_CH);
    motorCoast();

    // GPIO 34-39 are input-only with no internal pull-ups. If your encoder has
    // open-collector outputs, add external 10k pull-ups to 3.3V on A and B.
    // Same as the working version. NOTE: GPIO 35 has no internal pull-up (input-only pin),
    // so ENC_A needs an external 10k to 3.3V unless the encoder outputs are push-pull.
    pinMode(Config::ENC_A, INPUT_PULLUP);
    pinMode(Config::ENC_B, INPUT_PULLUP);
    encPrev = (uint8_t)((digitalRead(Config::ENC_A) << 1) | digitalRead(Config::ENC_B));
    attachInterrupt(digitalPinToInterrupt(Config::ENC_A), encISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Config::ENC_B), encISR, CHANGE);

    rail.last_ms = millis();
    if (Config::ENABLE_BLE) initializeBLE();
    else Serial.println("[BLE] disabled (Config::ENABLE_BLE = false), USB serial only");
    Serial.println("WILLY WONKA ESP32 READY (DIRECT STREAMING MODE)");
}

void loop() {
    if (bleConnected || usbLinked()) {
        digitalWrite(Config::LED_PIN, HIGH);
    } else if (millis() - lastBlink >= 500) {
        lastBlink = millis();
        ledState = !ledState;
        digitalWrite(Config::LED_PIN, ledState);
    }

    pollUSBSerial();
    gripperUpdate();
    railUpdate();

    if ((bleConnected || Config::USB_REPLIES) && millis() - lastTelemetry >= 200) {
        lastTelemetry = millis();
        char msg[96];
        snprintf(msg, sizeof msg, "RAIL pos_cm=%.1f target_cm=%.1f fault=%d\n",
                 railPosMm() / 10.0f, rail.target_mm / 10.0f, rail.fault ? rail.fault_code : 0);
        sendBLEMessage(String(msg));
    }

    delay(1);
}