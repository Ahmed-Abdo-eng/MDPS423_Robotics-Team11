/*
 * WILLY WONKA - ESP32 controller (no STM32)
 *
 *   Servos : PCA9685 over I2C (5 servos on channels 0-4)
 *   Rail   : L298N + DC motor + quadrature encoder, closed-loop position PID
 *   Link   : BLE (Nordic UART style service) to Willy_Wonka_Control.html
 *
 * Command protocol (newline terminated, case-insensitive):
 *   BASE:90  ARM1:90  ARM2:90  G_ROT:90  G_JAW:0    servo angle 0..180
 *   BASE_SPD:5  ...                                  servo speed 1..10
 *   RAIL:35                                          rail target in cm (0..100)
 *   RAIL_SPD:150                                     rail max PWM, 0..255
 *   RAIL_ZERO:0                                      current rail position becomes 0 cm
 *   STOP:0                                           freeze servos, coast rail
 *
 * Telemetry back over BLE (about 5 Hz):
 *   RAIL pos_cm=12.3 target_cm=35.0 fault=0
 *
 * Board : ESP32 DevKit 38-pin, Arduino core 3.x
 * Libs  : NimBLE-Arduino (Library Manager), Wire (built in)
 *
 * !! Before first real use:
 *    1. Calibrate COUNTS_PER_MM (see Config below).
 *    2. Tune the rail PID gains with the rail unloaded and low PWM.
 *    3. Confirm servo pulse range (500..2500 us) against your servos.
 */

#include <Arduino.h>
#include <Wire.h>
#include <NimBLEDevice.h>
#include "driver/gpio.h"   // gpio_get_level is safe inside the encoder ISR

// ============================================================
// Configuration
// ============================================================
namespace Config {

// Status LED (onboard, GPIO2)
constexpr int LED_PIN = 2;

// BLE
constexpr char DEVICE_NAME[] = "WILLY_WONKA";
constexpr char SERVICE_UUID[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char RX_CHAR_UUID[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";  // browser -> ESP32
constexpr char TX_CHAR_UUID[] = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";  // ESP32 -> browser
constexpr size_t MAX_COMMAND_LENGTH = 80;

// I2C to PCA9685
constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;
constexpr uint32_t I2C_CLOCK = 100000;

// L298N
constexpr int MOTOR_ENA = 25;   // PWM (remove the ENA jumper on the L298N)
constexpr int MOTOR_IN1 = 26;
constexpr int MOTOR_IN2 = 27;
constexpr uint32_t MOTOR_PWM_HZ = 10000;
constexpr uint8_t  MOTOR_PWM_BITS = 10;     // 0..1023
constexpr bool MOTOR_INVERT = false;        // flip if rail moves the wrong way

// Quadrature encoder
constexpr int ENC_A = 32;
constexpr int ENC_B = 33;
constexpr bool ENC_INVERT = false;          // flip if position counts backwards

// Rail geometry - REPLACE COUNTS_PER_MM after calibrating:
//   move the rail 100 mm, read the counts from telemetry, divide by 100.
constexpr float COUNTS_PER_MM  = 42.0f;
constexpr float RAIL_LENGTH_MM = 1000.0f;   // soft limit, UI max is 100 cm

constexpr uint32_t RAIL_PERIOD_MS = 10;     // control loop, 100 Hz

} // namespace Config

// ============================================================
// Helpers
// ============================================================
static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

// ============================================================
// PCA9685 (servo driver over I2C)
// ============================================================
namespace PCA {
constexpr uint8_t  ADDR          = 0x40;     // A0..A5 all low
constexpr float    OSC_HZ        = 25000000.0f;
constexpr uint8_t  PRESCALE_50HZ = 121;      // round(25e6 / (4096 * 50)) - 1
constexpr uint16_t SERVO_MIN_US  = 500;      // pulse at 0 deg
constexpr uint16_t SERVO_MAX_US  = 2500;     // pulse at 180 deg
constexpr float    RANGE_DEG     = 180.0f;

constexpr uint8_t REG_MODE1        = 0x00;
constexpr uint8_t REG_MODE2        = 0x01;
constexpr uint8_t REG_LED0_ON_L    = 0x06;
constexpr uint8_t REG_ALL_LED_ON_L = 0xFA;
constexpr uint8_t REG_PRESCALE     = 0xFE;

constexpr uint8_t MODE1_RESTART = 0x80;
constexpr uint8_t MODE1_SLEEP   = 0x10;
constexpr uint8_t MODE1_AI      = 0x20;      // register auto-increment
constexpr uint8_t MODE1_ALLCALL = 0x01;
constexpr uint8_t MODE2_OUTDRV  = 0x04;      // totem-pole outputs
} // namespace PCA

bool pcaWrite(uint8_t reg, const uint8_t* data, size_t n)
{
    Wire.beginTransmission(PCA::ADDR);
    Wire.write(reg);
    for (size_t i = 0; i < n; i++) Wire.write(data[i]);
    return Wire.endTransmission() == 0;
}

bool pcaWrite8(uint8_t reg, uint8_t v)
{
    return pcaWrite(reg, &v, 1);
}

bool pcaSetPWM(uint8_t ch, uint16_t on, uint16_t off)
{
    if (ch > 15) return false;
    uint8_t buf[4] = {
        (uint8_t)(on & 0xFF),  (uint8_t)(on >> 8),
        (uint8_t)(off & 0xFF), (uint8_t)(off >> 8)
    };
    return pcaWrite(PCA::REG_LED0_ON_L + 4 * ch, buf, 4);
}

bool pcaSetPulseUs(uint8_t ch, uint16_t us)
{
    // 50 Hz frame = 20000 us = 4096 ticks -> 0.2048 ticks per us
    uint16_t ticks = (uint16_t)(us * 0.2048f + 0.5f);
    if (ticks > 4095) ticks = 4095;
    return pcaSetPWM(ch, 0, ticks);
}

bool pcaInit()
{
    if (!pcaWrite8(PCA::REG_MODE2, PCA::MODE2_OUTDRV)) return false;
    if (!pcaWrite8(PCA::REG_MODE1, PCA::MODE1_AI | PCA::MODE1_ALLCALL)) return false;
    delay(1);

    uint8_t off[4] = {0x00, 0x00, 0x00, 0x10};        // all channels off
    if (!pcaWrite(PCA::REG_ALL_LED_ON_L, off, 4)) return false;

    // prescale can only be written while the chip is asleep
    if (!pcaWrite8(PCA::REG_MODE1, PCA::MODE1_SLEEP | PCA::MODE1_AI)) return false;
    if (!pcaWrite8(PCA::REG_PRESCALE, PCA::PRESCALE_50HZ)) return false;
    if (!pcaWrite8(PCA::REG_MODE1, PCA::MODE1_AI)) return false;
    delay(1);
    return pcaWrite8(PCA::REG_MODE1, PCA::MODE1_RESTART | PCA::MODE1_AI);
}

// ============================================================
// Servos (names match the web UI)
// ============================================================
struct ServoDef {
    const char* name;
    uint8_t     pca_ch;
};

const ServoDef SERVOS[] = {
    { "BASE",  0 },
    { "ARM1",  1 },   // shoulder
    { "ARM2",  2 },   // elbow
    { "G_ROT", 3 },   // wrist roll
    { "G_JAW", 4 },   // gripper jaw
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
bool     pcaOk = false;

void servoWriteAngle(size_t i, float angle)
{
    if (!pcaOk) return;
    float span = (float)(PCA::SERVO_MAX_US - PCA::SERVO_MIN_US);
    float us   = (float)PCA::SERVO_MIN_US + span * angle / PCA::RANGE_DEG;
    pcaSetPulseUs(SERVOS[i].pca_ch, (uint16_t)(us + 0.5f));
}

void servosInit()
{
    for (size_t i = 0; i < NUM_SERVOS; i++) {
        servoCur[i]   = 90.0f;
        servoTgt[i]   = 90.0f;
        servoSpd[i]   = DEFAULT_SPEED;
        servoKnown[i] = false;
    }
    servoLastTick = millis();
}

void servoSetTarget(size_t i, float angle)
{
    angle = clampf(angle, 0.0f, PCA::RANGE_DEG);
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
    encCount += Config::ENC_INVERT ? -step : step;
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
} rail;

void railStop()
{
    rail.enabled  = false;
    rail.integral = 0.0f;
    motorCoast();
    float p = railPosMm();
    rail.target_mm = rail.setpoint_mm = p;   // re-enabling won't lurch
}

void railSetTarget(float mm)
{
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

void railUpdate()
{
    uint32_t now = millis();
    if (now - rail.last_ms < Config::RAIL_PERIOD_MS) return;
    float dt = (float)(now - rail.last_ms) / 1000.0f;
    rail.last_ms = now;

    if (!rail.enabled || rail.fault) return;

    float pos = railPosMm();

    // ramp the setpoint toward the target: smooth moves, no integral windup
    float step = rail.max_speed_mm_s * dt;
    float diff = rail.target_mm - rail.setpoint_mm;
    rail.setpoint_mm += clampf(diff, -step, step);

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

    // Servo driver
    Wire.begin(Config::I2C_SDA, Config::I2C_SCL);
    Wire.setClock(Config::I2C_CLOCK);
    pcaOk = pcaInit();
    Serial.println(pcaOk ? "[PCA] Servo driver ready"
                         : "[PCA] INIT FAILED - check SDA/SCL, power, address");
    servosInit();

    // Rail motor driver
    pinMode(Config::MOTOR_IN1, OUTPUT);
    pinMode(Config::MOTOR_IN2, OUTPUT);
    ledcAttach(Config::MOTOR_ENA, Config::MOTOR_PWM_HZ, Config::MOTOR_PWM_BITS);
    motorCoast();

    // Encoder
    pinMode(Config::ENC_A, INPUT);
    pinMode(Config::ENC_B, INPUT);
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
