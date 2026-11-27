/*
 * WILLY WONKA - ESP32 Actuator & PID Rail Controller
 *
 *   Servos : 5 hobby servos on distinct GPIOs via LEDC PWM (50 Hz)
 *   Rail   : L298N + DC motor + quadrature encoder, closed-loop PID
 *   Link   : BLE UART (WILLY_WONKA) + USB Serial (115200 baud)
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include "driver/gpio.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================
// Configuration (verify pins & calibration against your hardware)
// ============================================================
namespace Config {

constexpr int LED_PIN = 2;

// BLE UART (Nordic UART style)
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

// Servo PWM: 50 Hz, 14-bit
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
constexpr bool MOTOR_INVERT = false;

// Quadrature encoder (x4 ISR)
constexpr int ENC_A = 32;
constexpr int ENC_B = 35;   // input-only on ESP32; use external/board pull-up if needed
constexpr bool ENC_INVERT = true;

// Rail geometry & PID
constexpr float COUNTS_PER_MM  = 18.75f;
constexpr float RAIL_LENGTH_MM = 835.0f;   // matches ik.py RAIL_D (83.5 cm)
constexpr uint32_t RAIL_PERIOD_MS = 10;    // 100 Hz control loop

constexpr uint32_t JOG_TIMEOUT_MS    = 300;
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

} // namespace Config

static float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

void sendBLEMessage(const String& message);

// ============================================================
// Servos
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

constexpr uint32_t SERVO_TICK_MS    = 20;
constexpr float    SERVO_STEP_SCALE = 0.5f;
constexpr uint8_t  DEFAULT_SPEED    = 10;

float    servoCur[NUM_SERVOS];
float    servoTgt[NUM_SERVOS];
uint8_t  servoSpd[NUM_SERVOS];
bool     servoKnown[NUM_SERVOS];
uint32_t servoLastTick = 0;

uint32_t servoUsToDuty(float us) {
    const float periodUs = 1000000.0f / (float)Config::SERVO_PWM_HZ;
    const float maxDuty  = (float)((1u << Config::SERVO_PWM_BITS) - 1);
    return (uint32_t)(us / periodUs * (maxDuty + 1.0f) + 0.5f);
}

void servoWriteAngle(size_t i, float angle) {
    float span = (float)(Config::SERVO_MAX_US - Config::SERVO_MIN_US);
    float us   = (float)Config::SERVO_MIN_US + span * angle / Config::SERVO_RANGE_DEG;
    ledcWrite(SERVOS[i].pin, servoUsToDuty(us));
}

void servosInit() {
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoCur[i]   = 90.0f;
        servoTgt[i]   = 90.0f;
        servoSpd[i]   = DEFAULT_SPEED;
        servoKnown[i] = false;

        ledcAttachChannel(SERVOS[i].pin, Config::SERVO_PWM_HZ, Config::SERVO_PWM_BITS,
                          Config::SERVO_LEDC_CH0 + (int)i);
        ledcWrite(SERVOS[i].pin, 0);
    }
    servoLastTick = millis();
}

void servoSetTarget(size_t i, float angle) {
    angle = clampf(angle, 0.0f, Config::SERVO_RANGE_DEG);
    servoTgt[i] = angle;
    if (!servoKnown[i]) {
        servoCur[i]   = angle;
        servoKnown[i] = true;
        servoWriteAngle(i, angle);
    }
}

void servoSetSpeed(size_t i, float value) {
    servoSpd[i] = (uint8_t)clampf(value, 1.0f, 10.0f);
}

void servosFreeze() {
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoTgt[i] = servoCur[i];
    }
}

void servosUpdate() {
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
    float kp = 20.0f, ki = 5.0f, kd = 0.5f;
    float max_speed_mm_s = 120.0f;
    float tolerance_mm   = 0.5f;
    int   max_duty       = 800;
    int   min_duty       = 0;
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

    int      dir_sign = 0;
    float    dir_ref_pos = 0.0f;
    uint32_t dbg_ms = 0;
} rail;

void railStop() {
    rail.testing  = false;
    rail.jogging  = false;
    rail.homing   = false;
    rail.enabled  = false;
    rail.integral = 0.0f;
    motorCoast();
    float p = railPosMm();
    rail.target_mm = rail.setpoint_mm = p;
}

void railSetTarget(float mm) {
    if (rail.testing || rail.jogging || rail.homing) motorCoast();
    rail.dir_sign  = 0;
    rail.testing   = false;
    rail.jogging   = false;
    rail.homing    = false;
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

void railJog(int duty) {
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

void railHome() {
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
        rail.fault = true;
        sendBLEMessage("ERR HOME_TIMEOUT\n");
    }
}

void railTestStart() {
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
        if (now - rail.jog_last_ms > Config::JOG_TIMEOUT_MS) railStop();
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
    float step = rail.max_speed_mm_s * dt;
    float diff = rail.target_mm - rail.setpoint_mm;
    rail.setpoint_mm += clampf(diff, -step, step);

    if (fabsf(rail.setpoint_mm - pos) > Config::MAX_FOLLOW_ERR_MM ||
        pos < -Config::LIMIT_MARGIN_MM ||
        pos > Config::RAIL_LENGTH_MM + Config::LIMIT_MARGIN_MM) {
        rail.fault = true;
        motorCoast();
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

    if (rail.min_duty > 0 && fabsf(out) > 0.0f && fabsf(out) < rail.min_duty) {
        out = (out > 0 ? 1.0f : -1.0f) * (float)rail.min_duty;
    }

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
                rail.fault = true;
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
            rail.fault = true;
            motorCoast();
            sendBLEMessage("ERR RAIL_STALL\n");
            return;
        }
    } else {
        rail.stall_start_ms = 0;
    }

    motorDrive((int)out);
}

// ============================================================
// BLE & Command Parser (supports single or comma-joined tokens)
// ============================================================
NimBLECharacteristic* txCharacteristic = nullptr;
volatile bool bleConnected = false;

void sendBLEMessage(const String& message) {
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
    float value = (colon < 0) ? 0.0f : tok.substring(colon + 1).toFloat();

    if (name == "STOP" || name == "ESTOP") {
        servosFreeze();
        railStop();
        sendBLEMessage("OK STOP\n");
        return;
    }
    if (name == "RAIL") {
        if (rail.testing) { sendBLEMessage("ERR BUSY_TEST\n"); return; }
        railSetTarget(value * 10.0f);   // cm -> mm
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
    if (name == "RAIL_JOG") {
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
                Serial.print("[BLE] ");
                Serial.println(line);
                handleLine(line);
            } else if (c != '\r') {
                if (bleLen < Config::MAX_COMMAND_LENGTH - 1) {
                    bleBuf[bleLen++] = c;
                } else {
                    bleLen = 0;
                    sendBLEMessage("ERR COMMAND_TOO_LONG\n");
                }
            }
        }
    }
};

void pollUSBSerial() {
    static char usbBuf[Config::MAX_COMMAND_LENGTH];
    static size_t usbLen = 0;
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n') {
            usbBuf[usbLen] = '\0';
            String line(usbBuf);
            line.trim();
            line.toUpperCase();
            usbLen = 0;
            Serial.print("[USB] ");
            Serial.println(line);
            handleLine(line);
        } else if (c != '\r') {
            if (usbLen < Config::MAX_COMMAND_LENGTH - 1) {
                usbBuf[usbLen++] = c;
            } else {
                usbLen = 0;
                Serial.println("[USB] ERR COMMAND_TOO_LONG");
            }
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

// ============================================================
// Setup & Loop
// ============================================================
unsigned long lastBlink     = 0;
bool          ledState      = false;
uint32_t      lastTelemetry = 0;

void setup() {
    Serial.begin(115200);
    pinMode(Config::LED_PIN, OUTPUT);
    digitalWrite(Config::LED_PIN, LOW);

    servosInit();

    pinMode(Config::MOTOR_IN1, OUTPUT);
    pinMode(Config::MOTOR_IN2, OUTPUT);
    ledcAttachChannel(Config::MOTOR_ENA, Config::MOTOR_PWM_HZ, Config::MOTOR_PWM_BITS,
                      Config::MOTOR_LEDC_CH);
    motorCoast();

    pinMode(Config::ENC_A, INPUT_PULLUP);
    pinMode(Config::ENC_B, INPUT);
    encPrev = (uint8_t)((digitalRead(Config::ENC_A) << 1) | digitalRead(Config::ENC_B));
    attachInterrupt(digitalPinToInterrupt(Config::ENC_A), encISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Config::ENC_B), encISR, CHANGE);

    rail.last_ms = millis();
    initializeBLE();
    Serial.println("WILLY WONKA ESP32 READY");
}

void loop() {
    if (bleConnected) {
        digitalWrite(Config::LED_PIN, HIGH);
    } else if (millis() - lastBlink >= 500) {
        lastBlink = millis();
        ledState = !ledState;
        digitalWrite(Config::LED_PIN, ledState);
    }

    pollUSBSerial();
    servosUpdate();
    railUpdate();

    if (bleConnected && millis() - lastTelemetry >= 200) {
        lastTelemetry = millis();
        char msg[96];
        snprintf(msg, sizeof msg, "RAIL pos_cm=%.1f target_cm=%.1f fault=%d\n",
                 railPosMm() / 10.0f, rail.target_mm / 10.0f, rail.fault ? 1 : 0);
        sendBLEMessage(String(msg));
    }

    delay(1);
}