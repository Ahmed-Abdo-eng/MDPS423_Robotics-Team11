/*
 * WILLY WONKA - ESP32 controller (no STM32, no servo driver)
 *
 *   Servos : 5 hobby servos, each driven directly from its own ESP32 GPIO (LEDC PWM, 50 Hz)
 *   Rail   : L298N + DC motor + quadrature encoder, closed-loop position PID
 *   Link   : BLE (Nordic UART style service) to Willy_Wonka_Control.html
 *
 * Command protocol (newline terminated, case-insensitive):
 *   BASE:90  ARM1:90  ARM2:90  G_ROT:90  G_JAW:0    servo angle 0..180
 *   BASE_SPD:5  ...                                  servo speed 1..10
 *   RAIL:35                                          rail target in cm (0..100)
 *   RAIL_SPD:150                                     rail max PWM, 0..255
 *   RAIL_ZERO:0                                      current rail position becomes 0 cm
 *   RAIL_JOG:120   RAIL_JOG:-120                     hold-to-move, signed PWM -255..255; RAIL_JOG:0 stops
 *   RAIL_HOME:0                                      drive toward 0 until the end stop, then set 0 there
 *   RAIL_TEST:0                                      short + pulse: checks (and auto-fixes) encoder direction
 *   RAIL_COUNTS:0                                    reply "COUNTS n" (raw encoder counts, for COUNTS_PER_MM)
 *   STOP:0                                           freeze servos, coast rail
 *
 * Telemetry back over BLE (about 5 Hz):
 *   RAIL pos_cm=12.3 target_cm=35.0 fault=0
 *
 * Board : ESP32 DevKit 38-pin, Arduino core 3.x
 * Libs  : NimBLE-Arduino (Library Manager)
 *
 * Servo wiring (each servo):
 *   signal (orange/white) -> its GPIO below
 *   V+     (red)          -> external 5-6 V supply (NOT the ESP32 pin)
 *   GND    (brown/black)  -> supply GND, and that GND MUST be common with the ESP32 GND
 *
 * !! Before first real use:
 *    1. Calibrate COUNTS_PER_MM (see Config below).
 *    2. Tune the rail PID gains with the rail unloaded and low PWM.
 *    3. Confirm servo pulse range (500..2500 us) against your servos.
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include "driver/gpio.h"   // gpio_get_level is safe inside the encoder ISR

// ============================================================
// Configuration
// ============================================================
namespace Config {

// Status LED (onboard, GPIO2)
constexpr int LED_PIN = 12;

// BLE
constexpr char DEVICE_NAME[] = "WILLY_WONKA";
constexpr char SERVICE_UUID[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char RX_CHAR_UUID[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";  // browser -> ESP32
constexpr char TX_CHAR_UUID[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";  // ESP32 -> browser
constexpr size_t MAX_COMMAND_LENGTH = 80;

// Servo pins (output-capable, not boot-strapping, not used elsewhere)
constexpr int SERVO_PIN_BASE  = 32;
constexpr int SERVO_PIN_ARM1  = 22;
constexpr int SERVO_PIN_ARM2  = 23;
constexpr int SERVO_PIN_G_ROT = 14;
constexpr int SERVO_PIN_G_JAW = 13;

// Servo PWM: 50 Hz, 14-bit -> 16384 ticks per 20 ms frame
constexpr uint32_t SERVO_PWM_HZ   = 50;
constexpr uint8_t  SERVO_PWM_BITS = 14;
constexpr uint16_t SERVO_MIN_US   = 500;     // pulse at 0 deg
constexpr uint16_t SERVO_MAX_US   = 2500;    // pulse at 180 deg
constexpr float    SERVO_RANGE_DEG = 180.0f;

// LEDC channels. The ESP32 pairs channels onto shared timers (0+1, 2+3, ...),
// and a timer has ONE frequency. Keep the 10 kHz motor PWM on its own timer
// (channel 1 stays unused) so it can't overwrite the 50 Hz servo timing.
constexpr int MOTOR_LEDC_CH  = 0;
constexpr int SERVO_LEDC_CH0 = 2;            // servos use channels 2..6

// L298N
constexpr int MOTOR_ENA = 25;   // PWM (remove the ENA jumper on the L298N)
constexpr int MOTOR_IN1 = 26;
constexpr int MOTOR_IN2 = 27;
constexpr uint32_t MOTOR_PWM_HZ = 10000;
constexpr uint8_t  MOTOR_PWM_BITS = 10;     // 0..1023
constexpr bool MOTOR_INVERT = false;        // flip if rail moves the wrong way

// Quadrature encoder
constexpr int ENC_A = 35;
constexpr int ENC_B = 32;
constexpr bool ENC_INVERT = true;          // flip if position counts backwards

// Rail geometry - REPLACE COUNTS_PER_MM after calibrating:
//   move the rail 100 mm, read the counts from telemetry, divide by 100.
constexpr float COUNTS_PER_MM  = 18.75f;
constexpr float RAIL_LENGTH_MM = 1000.0f;   // soft limit, UI max is 100 cm

constexpr uint32_t RAIL_PERIOD_MS = 10;     // control loop, 100 Hz

// Manual jog / auto-home
constexpr uint32_t JOG_TIMEOUT_MS    = 300;    // jog stops if no RAIL_JOG arrives for this long
constexpr int      HOME_DUTY         = 1000;    // 0..1000, driven toward 0 while homing (raise if it stalls early)
constexpr int32_t  HOME_STALL_COUNTS = 5;      // moved less than this ...
constexpr uint32_t HOME_STALL_MS     = 400;    // ... for this long = end stop reached
constexpr uint32_t HOME_TIMEOUT_MS   = 20000;  // give up (fault) if the end stop is never found

// Rail safety + direction self-test
constexpr float    MAX_FOLLOW_ERR_MM = 40.0f;  // fault if the rail strays from its setpoint by more than this
constexpr float    LIMIT_MARGIN_MM   = 30.0f;  // fault if position leaves 0..RAIL_LENGTH by more than this
constexpr int      TEST_DUTY         = 1000;    // 0..1000, RAIL_TEST pulse strength
constexpr uint32_t TEST_MS           = 250;    // RAIL_TEST pulse length
constexpr int32_t  TEST_MIN_COUNTS   = 10;     // less movement than this = encoder not seen
constexpr int      DIR_CHECK_DUTY    = 250;    // wrong-direction check runs while |drive| >= this (0..1000)
constexpr float    DIR_WRONG_MM      = 8.0f;   // fault if the rail moves this far AGAINST the drive direction
constexpr bool     DEBUG_RAIL        = true;   // print rail pos/drive/counts to Serial (5 Hz while moving)

} // namespace Config

// ============================================================
// Helpers
// ============================================================
static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

// ============================================================
// Servos - one GPIO each, PWM generated by the ESP32 LEDC peripheral
// (names match the web UI)
// ============================================================
struct ServoDef {
    const char* name;
    int         pin;
};

const ServoDef SERVOS[] = {
    { "BASE",  Config::SERVO_PIN_BASE  },
    { "ARM1",  Config::SERVO_PIN_ARM1  },   // shoulder
    { "ARM2",  Config::SERVO_PIN_ARM2  },   // elbow
    { "G_ROT", Config::SERVO_PIN_G_ROT },   // wrist roll
    { "G_JAW", Config::SERVO_PIN_G_JAW },   // gripper jaw
};
constexpr size_t NUM_SERVOS = sizeof(SERVOS) / sizeof(SERVOS[0]);

constexpr uint32_t SERVO_TICK_MS    = 20;    // ramp update period
constexpr float    SERVO_STEP_SCALE = 0.5f;  // deg per tick = speed * this
constexpr uint8_t  DEFAULT_SPEED    = 5;

float    servoCur[NUM_SERVOS];
float    servoTgt[NUM_SERVOS];
uint8_t  servoSpd[NUM_SERVOS];
bool     servoKnown[NUM_SERVOS];   // false until first command: jump straight there
uint32_t servoLastTick = 0;

// pulse width in microseconds -> LEDC duty ticks
uint32_t servoUsToDuty(float us)
{
    const float periodUs = 1000000.0f / (float)Config::SERVO_PWM_HZ;       // 20000 us
    const float maxDuty  = (float)((1u << Config::SERVO_PWM_BITS) - 1);
    return (uint32_t)(us / periodUs * (maxDuty + 1.0f) + 0.5f);
}

void servoWriteAngle(size_t i, float angle)
{
    float span = (float)(Config::SERVO_MAX_US - Config::SERVO_MIN_US);
    float us   = (float)Config::SERVO_MIN_US + span * angle / Config::SERVO_RANGE_DEG;
    ledcWrite(SERVOS[i].pin, servoUsToDuty(us));
}

void servosInit()
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoCur[i]   = 90.0f;
        servoTgt[i]   = 90.0f;
        servoSpd[i]   = DEFAULT_SPEED;
        servoKnown[i] = false;

        // Attach the pin but output no pulses (duty 0) until the first command,
        // so the servo stays limp instead of jumping to a guessed angle at boot.
        ledcAttachChannel(SERVOS[i].pin, Config::SERVO_PWM_HZ, Config::SERVO_PWM_BITS,
                          Config::SERVO_LEDC_CH0 + (int)i);
        ledcWrite(SERVOS[i].pin, 0);
    }
    servoLastTick = millis();
}

void servoSetTarget(size_t i, float angle)
{
    angle = clampf(angle, 0.0f, Config::SERVO_RANGE_DEG);
    servoTgt[i] = angle;
    if (!servoKnown[i]) {                 // first command: no ramp from a guessed angle
        servoCur[i]   = angle;
        servoKnown[i] = true;
        servoWriteAngle(i, angle);
    }
}

void servoSetSpeed(size_t i, float value)
{
    servoSpd[i] = (uint8_t)clampf(value, 1.0f, 10.0f);
}

void servosFreeze()
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoTgt[i] = servoCur[i];       // hold position
    }
}

void servosUpdate()
{
    uint32_t now = millis();
    if (now - servoLastTick < SERVO_TICK_MS) return;
    servoLastTick = now;

    for (size_t i = 0; i < NUM_SERVOS; i++) {
        if (!servoKnown[i] || servoCur[i] == servoTgt[i]) continue;

        float step = (float)servoSpd[i] * SERVO_STEP_SCALE;
        float diff = servoTgt[i] - servoCur[i];

        if (diff > step)       servoCur[i] += step;
        else if (diff < -step) servoCur[i] -= step;
        else                   servoCur[i]  = servoTgt[i];

        servoWriteAngle(i, servoCur[i]);
    }
}

// ============================================================
// Quadrature encoder (interrupt decoded, x4)
// ============================================================
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t encCount = 0;
volatile uint8_t encPrev  = 0;
volatile bool    encInvert = Config::ENC_INVERT;   // runtime copy: RAIL_TEST can flip it

// index = (previous AB << 2) | new AB  ->  step (+1, -1, 0)
const int8_t QUAD_TABLE[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

void IRAM_ATTR encISR()
{
    portENTER_CRITICAL_ISR(&encMux);
    uint8_t state = (gpio_get_level((gpio_num_t)Config::ENC_A) << 1) |
                    gpio_get_level((gpio_num_t)Config::ENC_B);
    uint8_t idx   = (encPrev << 2) | state;
    int8_t  step  = QUAD_TABLE[idx];
    encPrev = state;
    encCount += encInvert ? -step : step;
    portEXIT_CRITICAL_ISR(&encMux);
}

int32_t railCounts()
{
    portENTER_CRITICAL(&encMux);
    int32_t c = encCount;
    portEXIT_CRITICAL(&encMux);
    return c;
}

float railPosMm()
{
    return (float)railCounts() / Config::COUNTS_PER_MM;
}

void railZeroEncoder()
{
    portENTER_CRITICAL(&encMux);
    encCount = 0;
    portEXIT_CRITICAL(&encMux);
}

// ============================================================
// L298N motor driver
// ============================================================
constexpr int DUTY_MAX = 1000;   // internal duty scale: -1000..+1000

void motorSetPwm(uint32_t duty_abs)
{
    if (duty_abs > (uint32_t)DUTY_MAX) duty_abs = DUTY_MAX;
    uint32_t raw = duty_abs * ((1u << Config::MOTOR_PWM_BITS) - 1) / DUTY_MAX;
    ledcWrite(Config::MOTOR_ENA, raw);
}

void motorDrive(int duty)
{
    duty = (int)clampf((float)duty, -DUTY_MAX, DUTY_MAX);
    int dir = (duty > 0) ? 1 : (duty < 0 ? -1 : 0);
    if (Config::MOTOR_INVERT) dir = -dir;
    digitalWrite(Config::MOTOR_IN1, dir > 0);
    digitalWrite(Config::MOTOR_IN2, dir < 0);
    motorSetPwm(abs(duty));
}

void motorCoast()
{
    digitalWrite(Config::MOTOR_IN1, LOW);
    digitalWrite(Config::MOTOR_IN2, LOW);
    motorSetPwm(0);
}

void motorBrake()                 // both inputs high, full PWM
{
    digitalWrite(Config::MOTOR_IN1, HIGH);
    digitalWrite(Config::MOTOR_IN2, HIGH);
    motorSetPwm(DUTY_MAX);
}

// ============================================================
// Rail position controller (PID)
// ============================================================
struct RailCtl {
    float kp = 20.0f, ki = 5.0f, kd = 0.5f;   // duty units per mm: tune on the rail
    float max_speed_mm_s = 100.0f;            // setpoint ramp
    float tolerance_mm   = 0.5f;              // "arrived" window
    int   max_duty       = 800;               // set by RAIL_SPD
    int   min_duty       = 0;                 // raise if the rail stalls on small moves
    int   stall_duty     = 400;
    uint32_t stall_timeout_ms = 700;

    float target_mm   = 0.0f;
    float setpoint_mm = 0.0f;
    float integral    = 0.0f;
    float prev_err    = 0.0f;

    bool     enabled = false;
    bool     fault   = false;
    uint32_t last_ms = 0;
    uint32_t stall_start_ms = 0;
    float    stall_pos = 0.0f;

    bool     jogging = false;
    uint32_t jog_last_ms = 0;
    bool     homing = false;
    uint32_t home_start_ms = 0;
    uint32_t home_move_ms  = 0;
    int32_t  home_ref_counts = 0;

    bool     testing = false;
    uint32_t test_start_ms = 0;
    int32_t  test_ref_counts = 0;

    int      dir_sign = 0;          // wrong-direction detector
    float    dir_ref_pos = 0.0f;
    uint32_t dbg_ms = 0;
} rail;

void sendBLEMessage(const String& message);   // defined in the BLE section below

void railStop()
{
    rail.testing  = false;
    rail.jogging  = false;
    rail.homing   = false;
    rail.enabled  = false;
    rail.integral = 0.0f;
    motorCoast();
    float p = railPosMm();
    rail.target_mm = rail.setpoint_mm = p;   // re-enabling won't lurch
}

void railSetTarget(float mm)
{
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

void railZero()
{
    railZeroEncoder();
    rail.target_mm   = 0.0f;
    rail.setpoint_mm = 0.0f;
    rail.integral    = 0.0f;
    rail.prev_err    = 0.0f;
}

// Open-loop jog: call repeatedly while a button is held; stops by itself if the calls stop.
void railJog(int duty)
{
    if (duty == 0) { railStop(); return; }
    rail.enabled  = false;
    rail.testing  = false;
    rail.homing   = false;
    rail.fault    = false;
    rail.integral = 0.0f;
    rail.jogging  = true;
    rail.jog_last_ms = millis();
    motorDrive(duty);
}

// Auto-home: drive toward 0 slowly until the encoder stops moving (end stop), then zero there.
void railHome()
{
    rail.enabled  = false;
    rail.testing  = false;
    rail.jogging  = false;
    rail.fault    = false;
    rail.integral = 0.0f;
    rail.homing   = true;
    rail.home_start_ms = rail.home_move_ms = millis();
    rail.home_ref_counts = railCounts();
    motorDrive(-Config::HOME_DUTY);
}

void railHomeUpdate(uint32_t now)
{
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
        rail.fault = true;
        sendBLEMessage("ERR HOME_TIMEOUT\n");
    }
}

// Direction self-test: short pulse with POSITIVE drive. The encoder count must go UP.
// If it goes down the loop would be positive feedback (rail runs away), so flip the encoder sign.
void railTestStart()
{
    rail.enabled  = false;
    rail.jogging  = false;
    rail.homing   = false;
    rail.fault    = false;
    rail.integral = 0.0f;
    rail.testing  = true;
    rail.test_start_ms   = millis();
    rail.test_ref_counts = railCounts();
    motorDrive(Config::TEST_DUTY);
}

void railTestUpdate(uint32_t now)
{
    if (now - rail.test_start_ms < Config::TEST_MS) return;

    rail.testing = false;
    motorCoast();
    int32_t delta = railCounts() - rail.test_ref_counts;
    char msg[48];

    if (abs(delta) < Config::TEST_MIN_COUNTS) {
        snprintf(msg, sizeof msg, "ERR TEST_NO_MOVE counts=%ld\n", (long)delta);
        Serial.println("[RAIL] TEST: no encoder movement - check A/B wiring + encoder power, or raise TEST_DUTY");
    } else if (delta > 0) {
        snprintf(msg, sizeof msg, "OK TEST_DIR_OK counts=%ld\n", (long)delta);
        Serial.printf("[RAIL] TEST: direction OK (counts=%ld)\n", (long)delta);
    } else {
        encInvert = !encInvert;
        railZero();
        snprintf(msg, sizeof msg, "OK TEST_FLIPPED ENC_INVERT=%s\n", encInvert ? "true" : "false");
        Serial.print("[RAIL] TEST: encoder counted backwards. Fixed until reboot - set Config::ENC_INVERT = ");
        Serial.println(encInvert ? "true" : "false");
    }
    sendBLEMessage(String(msg));
}

void railUpdate()
{
    uint32_t now = millis();
    if (now - rail.last_ms < Config::RAIL_PERIOD_MS) return;
    float dt = (float)(now - rail.last_ms) / 1000.0f;
    rail.last_ms = now;

    if (rail.jogging) {
        if (Config::DEBUG_RAIL && now - rail.dbg_ms >= 200) {
            rail.dbg_ms = now;
            Serial.printf("[RAIL] jog counts=%ld pos=%.1fmm\n", (long)railCounts(), railPosMm());
        }
        if (now - rail.jog_last_ms > Config::JOG_TIMEOUT_MS) railStop();   // deadman
        return;
    }
    if (rail.homing) {
        railHomeUpdate(now);
        return;
    }
    if (rail.testing) {
        railTestUpdate(now);
        return;
    }

    if (!rail.enabled || rail.fault) return;

    float pos = railPosMm();

    // ramp the setpoint toward the target: smooth moves, no integral windup
    float step = rail.max_speed_mm_s * dt;
    float diff = rail.target_mm - rail.setpoint_mm;
    rail.setpoint_mm += clampf(diff, -step, step);

    // runaway protection: far from the setpoint, or off the ends of the rail -> fault + coast
    if (fabsf(rail.setpoint_mm - pos) > Config::MAX_FOLLOW_ERR_MM ||
        pos < -Config::LIMIT_MARGIN_MM ||
        pos > Config::RAIL_LENGTH_MM + Config::LIMIT_MARGIN_MM) {
        rail.fault = true;
        motorCoast();
        sendBLEMessage("ERR RAIL_RUNAWAY\n");
        Serial.println("[RAIL] RUNAWAY - send RAIL_TEST (direction), check COUNTS_PER_MM and the L298N ENA jumper");
        return;
    }

    // arrived: hold still, don't hunt around the target
    if (fabsf(rail.target_mm - pos) <= rail.tolerance_mm &&
        fabsf(rail.target_mm - rail.setpoint_mm) < 0.001f) {
        rail.integral = 0.0f;
        rail.stall_start_ms = 0;
        motorBrake();
        return;
    }

    float err = rail.setpoint_mm - pos;

    rail.integral += err * dt;
    if (rail.ki > 0.0f) {                       // anti-windup
        float lim = (float)rail.max_duty / rail.ki;
        rail.integral = clampf(rail.integral, -lim, lim);
    }

    float deriv = (err - rail.prev_err) / dt;
    rail.prev_err = err;

    float out = rail.kp * err + rail.ki * rail.integral + rail.kd * deriv;
    out = clampf(out, -(float)rail.max_duty, (float)rail.max_duty);

    if (rail.min_duty > 0 && fabsf(out) > 0.0f && fabsf(out) < rail.min_duty) {
        out = (out > 0 ? 1.0f : -1.0f) * (float)rail.min_duty;
    }

    // wrong-direction detector: driving one way while the position goes the other = positive feedback
    if (fabsf(out) >= (float)Config::DIR_CHECK_DUTY) {
        int sgn = (out > 0.0f) ? 1 : -1;
        if (rail.dir_sign != sgn) {                       // new drive direction: restart the reference
            rail.dir_sign = sgn;
            rail.dir_ref_pos = pos;
        } else {
            float moved = (pos - rail.dir_ref_pos) * (float)sgn;   // + = moved the way we drive
            if (moved > Config::DIR_WRONG_MM) {
                rail.dir_ref_pos = pos;
            } else if (moved < -Config::DIR_WRONG_MM) {
                rail.fault = true;
                motorCoast();
                sendBLEMessage("ERR RAIL_WRONG_DIR\n");
                Serial.println("[RAIL] WRONG DIRECTION: position moves opposite to the drive. Flip ENC_INVERT (run RAIL_TEST).");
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

    // stall protection: high drive but no movement -> fault and coast
    if (fabsf(out) >= (float)rail.stall_duty) {
        if (rail.stall_start_ms == 0) {
            rail.stall_start_ms = now;
            rail.stall_pos = pos;
        } else if (fabsf(pos - rail.stall_pos) > 0.5f) {
            rail.stall_start_ms = now;
            rail.stall_pos = pos;
        } else if (now - rail.stall_start_ms > rail.stall_timeout_ms) {
            rail.fault = true;
            motorCoast();
            return;
        }
    } else {
        rail.stall_start_ms = 0;
    }

    motorDrive((int)out);
}

// ============================================================
// BLE
// ============================================================
NimBLECharacteristic* txCharacteristic = nullptr;
bool bleConnected = false;

void sendBLEMessage(const String& message)
{
    if (!bleConnected || txCharacteristic == nullptr) return;
    txCharacteristic->setValue(message.c_str());
    txCharacteristic->notify();
}

// ============================================================
// Command handling
// ============================================================
char   commandBuffer[Config::MAX_COMMAND_LENGTH];
size_t commandLength = 0;

void handleCommand(const String& line)
{
    int colon = line.indexOf(':');
    String name = (colon < 0) ? line : line.substring(0, colon);
    float value = (colon < 0) ? 0.0f : line.substring(colon + 1).toFloat();

    if (name == "STOP" || name == "ESTOP") {
        servosFreeze();
        railStop();
        sendBLEMessage("OK STOP\n");
        return;
    }

    if (name == "RAIL") {
        if (rail.testing) { sendBLEMessage("ERR BUSY_TEST\n"); return; }   // let the test finish
        railSetTarget(value * 10.0f);            // UI sends cm, controller uses mm
        return;
    }

    if (name == "RAIL_SPD") {
        rail.max_duty = (int)clampf(value * DUTY_MAX / 255.0f, 1.0f, DUTY_MAX);
        return;
    }

    if (name == "RAIL_ZERO") {
        railZero();
        sendBLEMessage("OK RAIL_ZERO\n");
        return;
    }

    if (name == "RAIL_JOG") {                    // signed PWM -255..255, 0 = stop
        railJog((int)clampf(value * DUTY_MAX / 255.0f, -(float)DUTY_MAX, (float)DUTY_MAX));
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

    // Servos: NAME or NAME_SPD
    bool isSpeed = name.endsWith("_SPD");
    String base = isSpeed ? name.substring(0, name.length() - 4) : name;

    for (size_t i = 0; i < NUM_SERVOS; i++) {
        if (base == SERVOS[i].name) {
            if (isSpeed) servoSetSpeed(i, value);
            else         servoSetTarget(i, value);
            return;
        }
    }

    sendBLEMessage("ERR UNKNOWN_CMD " + name + "\n");
}

void processCommand()
{
    if (commandLength == 0) return;

    commandBuffer[commandLength] = '\0';
    String line(commandBuffer);
    line.trim();
    line.toUpperCase();
    commandLength = 0;

    Serial.print("[BLE] ");
    Serial.println(line);

    handleCommand(line);
}

// ============================================================
// BLE callbacks
// ============================================================
class ServerCallbacks : public NimBLEServerCallbacks
{
    void onConnect(NimBLEServer* server, NimBLEConnInfo& connectionInfo) override
    {
        bleConnected = true;
        Serial.println("[BLE] Client connected");
    }

    void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connectionInfo, int reason) override
    {
        bleConnected = false;
        Serial.println("[BLE] Client disconnected");
        NimBLEDevice::startAdvertising();
    }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks
{
    void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& connectionInfo) override
    {
        std::string value = characteristic->getValue();

        for (char c : value) {
            if (c == '\n') {
                processCommand();
            }
            else if (c != '\r') {
                if (commandLength < Config::MAX_COMMAND_LENGTH - 1) {
                    commandBuffer[commandLength++] = c;
                } else {
                    commandLength = 0;
                    sendBLEMessage("ERR COMMAND_TOO_LONG\n");
                }
            }
        }
    }
};

void initializeBLE()
{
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

    Serial.print("[BLE] Advertising as ");
    Serial.println(Config::DEVICE_NAME);
}

// ============================================================
// Setup
// ============================================================
unsigned long lastBlink    = 0;
bool          ledState     = false;
uint32_t      lastTelemetry = 0;

void setup()
{
    Serial.begin(115200);

    pinMode(Config::LED_PIN, OUTPUT);
    digitalWrite(Config::LED_PIN, LOW);

    // Servos (direct GPIO PWM)
    servosInit();
    Serial.println("[SERVO] 5 servos attached to GPIO, idle until first command");

    // Rail motor driver
    pinMode(Config::MOTOR_IN1, OUTPUT);
    pinMode(Config::MOTOR_IN2, OUTPUT);
    ledcAttachChannel(Config::MOTOR_ENA, Config::MOTOR_PWM_HZ, Config::MOTOR_PWM_BITS,
                      Config::MOTOR_LEDC_CH);
    motorCoast();

    // Encoder
    pinMode(Config::ENC_A, INPUT_PULLUP);
    pinMode(Config::ENC_B, INPUT_PULLUP);
    encPrev = (digitalRead(Config::ENC_A) << 1) | digitalRead(Config::ENC_B);
    attachInterrupt(digitalPinToInterrupt(Config::ENC_A), encISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Config::ENC_B), encISR, CHANGE);

    rail.last_ms = millis();

    initializeBLE();
    Serial.println("WILLY WONKA ESP32 READY");
}

// ============================================================
// Main loop
// ============================================================
void loop()
{
    // Status LED: solid when a client is connected, blink while waiting
    if (bleConnected) {
        digitalWrite(Config::LED_PIN, HIGH);
    } else if (millis() - lastBlink >= 500) {
        lastBlink = millis();
        ledState = !ledState;
        digitalWrite(Config::LED_PIN, ledState);
    }

    servosUpdate();
    railUpdate();

    // Telemetry for the browser log, about 5 Hz
    if (bleConnected && millis() - lastTelemetry >= 200) {
        lastTelemetry = millis();
        char msg[96];
        snprintf(msg, sizeof msg, "RAIL pos_cm=%.1f target_cm=%.1f fault=%d\n",
                 railPosMm() / 10.0f, rail.target_mm / 10.0f, rail.fault ? 1 : 0);
        sendBLEMessage(String(msg));
    }

    delay(1);
}