/*
 * Project : Willy Wonka
 * Module  : ESP32 BLE-to-UART Bridge
 *
 * Description:
 *   Receives commands from a BLE client and forwards them to an
 *   STM32 over UART2.
 *
 * Architecture:
 *   Web Control Hub <-> BLE <-> ESP32 <-> UART2 <-> STM32
 *
 * Command examples:
 *   BASE:90
 *   ARM1:45
 *   ARM2:120
 *   G_ROT:90
 *   G_JAW:30
 *   BASE_SPD:5
 *   RAIL:35
 *   RAIL_SPD:150
 *   RAIL_ZERO:0
 *   STOP:0
 *
 * Target:
 *   ESP32 Arduino Core 3.x
 *
 * Library:
 *   NimBLE-Arduino (install through Arduino Library Manager)
 */

#include <Arduino.h>
#include <NimBLEDevice.h>

// ============================================================
// Configuration
// ============================================================

namespace Config {

constexpr int LED_PIN = 2;   // onboard LED on most ESP32 DevKits

constexpr char DEVICE_NAME[] = "WILLY_WONKA";

// UART connection to STM32
constexpr uint32_t UART_BAUD = 115200;
constexpr int UART_TX_PIN = 17;
constexpr int UART_RX_PIN = 16;

// BLE UART service and characteristics
constexpr char SERVICE_UUID[] =
    "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";

constexpr char RX_CHAR_UUID[] =
    "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";

constexpr char TX_CHAR_UUID[] =
    "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

// Maximum command length
constexpr size_t MAX_COMMAND_LENGTH = 80;

} // namespace Config

// ============================================================
// UART
// ============================================================

HardwareSerial STM32(2);

// ============================================================
// BLE
// ============================================================

NimBLECharacteristic* txCharacteristic = nullptr;

bool bleConnected = false;

unsigned long lastBlink = 0;
bool ledState = false;

// ============================================================
// Command handling
// ============================================================

char commandBuffer[Config::MAX_COMMAND_LENGTH];
size_t commandLength = 0;

void sendBLEMessage(const String& message)
{
    if (!bleConnected || txCharacteristic == nullptr) {
        return;
    }

    txCharacteristic->setValue(message.c_str());
    txCharacteristic->notify();
}

void processCommand()
{
    if (commandLength == 0) {
        return;
    }

    commandBuffer[commandLength] = '\0';

    // Forward the command to the STM32.
    STM32.write(
        reinterpret_cast<const uint8_t*>(commandBuffer),
        commandLength
    );

    STM32.write('\n');

    Serial.print("[BLE -> UART] ");
    Serial.println(commandBuffer);

    commandLength = 0;
}

// ============================================================
// BLE connection callbacks
// ============================================================

class ServerCallbacks : public NimBLEServerCallbacks
{
    void onConnect(
        NimBLEServer* server,
        NimBLEConnInfo& connectionInfo
    ) override
    {
        bleConnected = true;
        Serial.println("[BLE] Client connected");
    }

    void onDisconnect(
        NimBLEServer* server,
        NimBLEConnInfo& connectionInfo,
        int reason
    ) override
    {
        bleConnected = false;
        Serial.println("[BLE] Client disconnected");

        NimBLEDevice::startAdvertising();
    }
};

// ============================================================
// BLE command receiver
// ============================================================

class CommandCallbacks : public NimBLECharacteristicCallbacks
{
    void onWrite(
        NimBLECharacteristic* characteristic,
        NimBLEConnInfo& connectionInfo
    ) override
    {
        std::string value = characteristic->getValue();

        for (char c : value) {

            if (c == '\n') {
                processCommand();
            }
            else if (c != '\r') {

                if (commandLength < Config::MAX_COMMAND_LENGTH - 1) {
                    commandBuffer[commandLength++] = c;
                }
                else {
                    commandLength = 0;
                    Serial.println("[BLE] ERR COMMAND_TOO_LONG");
                    sendBLEMessage("ERR COMMAND_TOO_LONG\n");
                }
            }
        }
    }
};

// ============================================================
// BLE initialization
// ============================================================

void initializeBLE()
{
    NimBLEDevice::init(Config::DEVICE_NAME);

    NimBLEServer* server = NimBLEDevice::createServer();

    server->setCallbacks(new ServerCallbacks());

    NimBLEService* service =
        server->createService(Config::SERVICE_UUID);

    // ESP32 receives commands through this characteristic.
    NimBLECharacteristic* rxCharacteristic =
        service->createCharacteristic(
            Config::RX_CHAR_UUID,
            NIMBLE_PROPERTY::WRITE |
            NIMBLE_PROPERTY::WRITE_NR
        );

    rxCharacteristic->setCallbacks(new CommandCallbacks());

    // ESP32 sends STM32 responses through this characteristic.
    txCharacteristic =
        service->createCharacteristic(
            Config::TX_CHAR_UUID,
            NIMBLE_PROPERTY::NOTIFY |
            NIMBLE_PROPERTY::READ
        );

    service->start();

    NimBLEAdvertising* advertising =
        NimBLEDevice::getAdvertising();

    advertising->addServiceUUID(Config::SERVICE_UUID);
    advertising->start();

    Serial.println("[BLE] Advertising started");
    Serial.print("[BLE] Device name: ");
    Serial.println(Config::DEVICE_NAME);
}

// ============================================================
// Setup
// ============================================================

void setup()
{
    Serial.begin(115200);

    pinMode(Config::LED_PIN, OUTPUT);
    digitalWrite(Config::LED_PIN, LOW);

    STM32.begin(
        Config::UART_BAUD,
        SERIAL_8N1,
        Config::UART_RX_PIN,
        Config::UART_TX_PIN
    );

    initializeBLE();

    Serial.println("WILLY WONKA BLE-UART BRIDGE READY");
}

// ============================================================
// Main loop
// ============================================================

void loop()
{
    if (bleConnected) {
        digitalWrite(Config::LED_PIN, HIGH);          // solid = connected
    } else if (millis() - lastBlink >= 500) {         // blink = waiting
        lastBlink = millis();
        ledState = !ledState;
        digitalWrite(Config::LED_PIN, ledState);
        Serial.println(ledState ? "LED ON" : "LED OFF");   // temporary test
    }

    // Forward responses from STM32 to the BLE client.
    static String responseBuffer;

    while (STM32.available() > 0) {

        char c = static_cast<char>(STM32.read());

        if (c == '\n') {

            responseBuffer.trim();

            if (responseBuffer.length() > 0) {

                Serial.print("[UART -> BLE] ");
                Serial.println(responseBuffer);

                sendBLEMessage(responseBuffer + "\n");
            }

            responseBuffer = "";
        }
        else if (c != '\r') {

            if (responseBuffer.length() < Config::MAX_COMMAND_LENGTH) {
                responseBuffer += c;
            }
            else {
                responseBuffer = "";
            }
        }
    }

    delay(1);
}
