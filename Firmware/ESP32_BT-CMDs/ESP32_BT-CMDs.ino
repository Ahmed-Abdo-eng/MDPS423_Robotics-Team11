/*
 * Project : Willy Wonka
 * Module  : ESP32 BLE-to-UART Bridge with UART Debugging
 *
 * Architecture:
 *   Web Control Hub <-> BLE <-> ESP32 <-> UART2 <-> STM32
 *             USB Serial <-> ESP32 <-> UART2 <-> STM32 (Added)
 *
 * Target:
 *   ESP32 Arduino Core 3.x
 *
 * Library:
 *   NimBLE-Arduino
 */

#include <Arduino.h>
#include <NimBLEDevice.h>

// ============================================================
// Configuration
// ============================================================

namespace Config {

constexpr int LED_PIN = 2;

constexpr unsigned long BLINK_WAITING_MS   = 100;
constexpr unsigned long BLINK_CONNECTED_MS = 400;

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

// Maximum command and response lengths
constexpr size_t MAX_COMMAND_LENGTH = 80;
constexpr size_t MAX_RESPONSE_LENGTH = 160;

} // namespace Config

// ============================================================
// UART
// ============================================================

HardwareSerial STM32(2);

// ============================================================
// BLE
// ============================================================

NimBLECharacteristic* txCharacteristic = nullptr;

volatile bool bleConnected = false;

unsigned long lastBlink = 0;
bool ledState = false;

// ============================================================
// Command buffers
// ============================================================

char commandBuffer[Config::MAX_COMMAND_LENGTH];
size_t commandLength = 0;

// ============================================================
// Debug helpers
// ============================================================

void printHex(const uint8_t* data, size_t length)
{
    for (size_t i = 0; i < length; i++) {
        Serial.printf("%02X ", data[i]);
    }
    Serial.println();
}

void sendBLEMessage(const String& message)
{
    if (!bleConnected || txCharacteristic == nullptr) {
        return;
    }

    txCharacteristic->setValue(message.c_str());
    txCharacteristic->notify();
}

// ============================================================
// Process command (shared between BLE and USB Serial) and transmit over UART2
// ============================================================

void processCommandSource(const char* sourceName, const char* data, size_t length)
{
    if (length == 0) {
        return;
    }

    Serial.println();
    Serial.print("========== ");
    Serial.print(sourceName);
    Serial.println(" COMMAND ==========");

    Serial.print("ASCII: ");
    Serial.write(data, length);
    Serial.println();

    Serial.print("Length: ");
    Serial.println(length);

    Serial.print("RX HEX: ");
    printHex(reinterpret_cast<const uint8_t*>(data), length);

    // Transmit the command followed by newline over UART2.
    size_t bytesWritten = STM32.write(reinterpret_cast<const uint8_t*>(data), length);
    size_t newlineWritten = STM32.write('\n');

    // Wait until UART transmission completes.
    STM32.flush();

    Serial.print("UART bytes written: ");
    Serial.print(bytesWritten);
    Serial.print(" + newline: ");
    Serial.println(newlineWritten);

    if (bytesWritten != length || newlineWritten != 1) {
        Serial.println("[UART TX] ERROR: Incomplete write!");
    } else {
        Serial.println("[UART TX] Write completed.");
    }

    Serial.println("=================================");
    Serial.println();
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

        Serial.println();
        Serial.println("[BLE] Client connected");
    }

    void onDisconnect(
        NimBLEServer* server,
        NimBLEConnInfo& connectionInfo,
        int reason
    ) override
    {
        bleConnected = false;

        // Discard any incomplete command.
        commandLength = 0;

        Serial.print("[BLE] Client disconnected. Reason: ");
        Serial.println(reason);

        NimBLEDevice::startAdvertising();

        Serial.println("[BLE] Advertising restarted");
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

        Serial.print("[BLE RX] Received ");
        Serial.print(value.size());
        Serial.println(" bytes");

        Serial.print("[BLE RX] Raw HEX: ");

        if (!value.empty()) {
            printHex(
                reinterpret_cast<const uint8_t*>(value.data()),
                value.size()
            );
        } else {
            Serial.println("(empty)");
        }

        for (char c : value) {

            if (c == '\n') {
                commandBuffer[commandLength] = '\0';
                processCommandSource("BLE", commandBuffer, commandLength);
                commandLength = 0;
            }
            else if (c != '\r') {

                if (commandLength <
                    Config::MAX_COMMAND_LENGTH - 1) {

                    commandBuffer[commandLength++] = c;
                }
                else {
                    Serial.println(
                        "[BLE] ERROR: Command too long; discarded"
                    );

                    commandLength = 0;

                    sendBLEMessage(
                        "ERR COMMAND_TOO_LONG\n"
                    );
                }
            }
        }
    }
};

// ============================================================
// USB Serial input reader
// ============================================================

void pollUSBSerial()
{
    static char usbBuffer[Config::MAX_COMMAND_LENGTH];
    static size_t usbLength = 0;

    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());

        if (c == '\n') {
            usbBuffer[usbLength] = '\0';
            processCommandSource("USB SERIAL", usbBuffer, usbLength);
            usbLength = 0;
        }
        else if (c != '\r') {
            if (usbLength < Config::MAX_COMMAND_LENGTH - 1) {
                usbBuffer[usbLength++] = c;
            } else {
                Serial.println("[USB SERIAL] ERROR: Command too long; discarded");
                usbLength = 0;
            }
        }
    }
}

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

    Serial.print("[BLE] Service UUID: ");
    Serial.println(Config::SERVICE_UUID);

    Serial.print("[BLE] RX UUID: ");
    Serial.println(Config::RX_CHAR_UUID);

    Serial.print("[BLE] TX UUID: ");
    Serial.println(Config::TX_CHAR_UUID);
}

// ============================================================
// STM32 UART receive debugging
// ============================================================

void pollSTM32UART()
{
    static String responseBuffer;

    while (STM32.available() > 0) {

        int incoming = STM32.read();

        if (incoming < 0) {
            break;
        }

        uint8_t receivedByte = static_cast<uint8_t>(incoming);
        char c = static_cast<char>(receivedByte);

        // A complete response line has arrived.
        if (c == '\n') {

            responseBuffer.trim();

            if (responseBuffer.length() > 0) {

                Serial.println();
                Serial.println("========== STM32 UART RX ==========");

                Serial.print("ASCII: ");
                Serial.println(responseBuffer);

                Serial.print("Length: ");
                Serial.println(responseBuffer.length());

                Serial.print("UART RX HEX: ");

                for (size_t i = 0;
                     i < responseBuffer.length();
                     i++) {

                    Serial.printf(
                        "%02X ",
                        static_cast<uint8_t>(responseBuffer[i])
                    );
                }

                Serial.println();
                Serial.println("===================================");

                // Forward STM32 response to the BLE client.
                sendBLEMessage(responseBuffer + "\n");
            }

            responseBuffer = "";
        }
        else if (c != '\r') {

            if (responseBuffer.length() <
                Config::MAX_RESPONSE_LENGTH) {

                responseBuffer += c;
            }
            else {
                Serial.println(
                    "[UART RX] ERROR: Response too long; resetting buffer"
                );

                responseBuffer = "";
            }
        }
    }
}

// ============================================================
// Setup
// ============================================================

void setup()
{
    Serial.begin(115200);
    delay(500);

    Serial.println();
    Serial.println("====================================");
    Serial.println(" WILLY WONKA BLE-UART DEBUG BRIDGE");
    Serial.println("====================================");

    // Status LED
    pinMode(Config::LED_PIN, OUTPUT);
    digitalWrite(Config::LED_PIN, LOW);

    // Initialize UART2.
    STM32.begin(
        Config::UART_BAUD,
        SERIAL_8N1,
        Config::UART_RX_PIN,
        Config::UART_TX_PIN
    );

    Serial.println("[UART] UART2 initialized");
    Serial.print("[UART] Baud rate: ");
    Serial.println(Config::UART_BAUD);

    Serial.print("[UART] ESP32 TX GPIO: ");
    Serial.println(Config::UART_TX_PIN);

    Serial.print("[UART] ESP32 RX GPIO: ");
    Serial.println(Config::UART_RX_PIN);

    Serial.println("[UART] Format: 8N1");

    initializeBLE();

    Serial.println();
    Serial.println("WILLY WONKA BLE-UART BRIDGE READY");
    Serial.println("Waiting for BLE commands or USB Serial input...");
}

// ============================================================
// Main loop
// ============================================================

void loop()
{
    // LED: fast blink while waiting; slower when connected.
    const unsigned long interval =
        bleConnected
            ? Config::BLINK_CONNECTED_MS
            : Config::BLINK_WAITING_MS;

    if (millis() - lastBlink >= interval) {

        lastBlink = millis();

        ledState = !ledState;
        digitalWrite(Config::LED_PIN, ledState);

        if (ledState) {
            if (bleConnected) {
                Serial.println("[STATUS] BLE connected");
            } else {
               // Serial.println("[STATUS] Waiting for BLE connection...");
            }
        }
    }

    // Receive commands typed into the Arduino Serial Monitor (USB)
    pollUSBSerial();

    // Receive and debug STM32 UART responses.
    pollSTM32UART();

    delay(1);
}