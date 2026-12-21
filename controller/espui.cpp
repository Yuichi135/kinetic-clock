#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <time.h>
#include <ESPUI.h>
#include "secrets.h"
#include "controller.h"

const char *TZ_NL = "CET-1CEST,M3.5.0,M10.5.0/3"; // Default, timezone NL
static bool wasConnected = false;
static unsigned long lastAttempt = 0;
static unsigned long retryDelay = 10000;
const unsigned long maxDelay = 300000;

Controller controller;

struct MotorControl
{
    uint16_t idUpdate;
    uint16_t idPos[2];
};

const uint8_t MAX_UNITS = 6;
const uint16_t MAX_MOTORS = 24;
MotorControl motorControls[24];

uint16_t controlAId;
uint16_t controlBId;

uint16_t speedId;
uint16_t accelerationId;
uint16_t timedId;
uint16_t modeId;
uint16_t directionId;
uint16_t shuffleHandsId;

uint16_t devicesId;

uint16_t ledId;
uint16_t pulseId;

uint16_t displayId;

void unitUpdate(int unit)
{
    int16_t posA = ESPUI.getControl(motorControls[unit].idPos[0])->value.toInt() * Controller::microsteps;
    int16_t posB = ESPUI.getControl(motorControls[unit].idPos[1])->value.toInt() * Controller::microsteps;
    Serial.printf("Unit %d: %d, %d\n", unit + 1, posA, posB);

    Protocol::SingleTargetCommand cmd;
    cmd.motorIndex = unit % 4;
    cmd.target = Protocol::MotorPositions{posA, posB};
    controller.send(cmd, unit / 6);
}

void generalCallback(Control *sender, int type) {}

void btnUnitCallback(Control *sender, int event)
{
    if (event != B_UP)
        return;

    Serial.printf("Button %d pressed\n", sender->id);
    for (int unit = 0; unit < MAX_MOTORS; unit++)
    {
        if (sender->id == motorControls[unit].idUpdate)
        {
            unitUpdate(unit);
            break;
        }
    }
}

void btnControlCallback(Control *sender, int event)
{
    if (event != B_UP)
        return;

    int16_t posA = ESPUI.getControl(controlAId)->value.toInt();
    int16_t posB = ESPUI.getControl(controlBId)->value.toInt();

    Serial.printf("Button %d pressed\n", sender->id);
    for (int unit = 0; unit < MAX_MOTORS; unit++)
    {
        ESPUI.updateNumber(motorControls[unit].idPos[0], posA);
        ESPUI.updateNumber(motorControls[unit].idPos[1], posB);
    }

    MotorPositions mpos{posA, posB};

    Protocol::TargetCommand cmd;
    for (int i = 0; i < 4; i++)
        cmd.positions[i] = mpos;

    controller.sendToAll(cmd);
}

void btnLimitsCallback(Control *sender, int event)
{
    if (event != B_UP)
        return;

    float speed = ESPUI.getControl(speedId)->value.toFloat();
    float acceleration = ESPUI.getControl(accelerationId)->value.toFloat();
    uint16_t timeMs = static_cast<uint16_t>(constrain(ESPUI.getControl(timedId)->value.toInt(), 0L, 65535L));
    uint8_t mode = ESPUI.getControl(modeId)->value.toInt();
    uint8_t direction = ESPUI.getControl(directionId)->value.toInt();
    uint8_t shuffleHands = ESPUI.getControl(shuffleHandsId)->value.toInt();

    Serial.printf("Updating limits: speed=%d, acceleration=%d, timeMs=%d, mode=%d\n", speed, acceleration, timeMs, mode);

    controller.sendToAll(Protocol::LimitsCommand{acceleration, speed, timeMs});
    controller.sendToAll(Protocol::BehaviourCommand{static_cast<TransitionTime>(mode), static_cast<TransitionDirection>(direction), shuffleHands});
}

void btnLedCallback(Control *sender, int event)
{
    if (event != B_UP)
        return;

    uint16_t led = ESPUI.getControl(ledId)->value.toInt();
    uint16_t pulse = ESPUI.getControl(pulseId)->value.toInt();

    Serial.printf("Updating LED: led=%d, pulse=%d\n", led, pulse);

    controller.sendToAll(Protocol::LedCommand{(pulse > 0) ? 1 : led, pulse});
}

void btnDisplayCallback(Control *sender, int event)
{
    if (event != B_UP)
        return;

    int16_t displayValue = ESPUI.getControl(displayId)->value.toInt();
    Serial.printf("Updating display to %d\n", displayValue);
    controller.showDigit(displayValue, 0);
    controller.showDigit(displayValue, 1);
}

void selectCallback(Control *sender, int event)
{
    Serial.printf("Select %d changed to %s\n", sender->id, sender->value.c_str());

    switch (sender->value.c_str()[0])
    {
    case 'M':
        controller.setMode(Controller::MANUAL);
        break;
    case 'D':
        controller.setMode(Controller::DIGITAL_CLOCK);
        break;
    case 'A':
        controller.setMode(Controller::ANALOG_CLOCK);
        break;
    default:
        Serial.println("Unknown mode selected");
        break;
    }
}

void createMotorGroup(const char *name, uint16_t moduleIndex)
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, name, "Unit 1", ControlColor::Turquoise, Control::noParent);
    uint16_t offset = moduleIndex * 4;

    for (int unit = 0; unit < 4; unit++)
    {
        if (unit > 0)
            ESPUI.addControl(ControlType::Label, "", "Unit " + String(unit + 1), ControlColor::None, panel);

        for (int n = 0; n < 2; n++)
        {
            int i = unit * 2 + n;
            motorControls[unit + offset].idPos[n] = ESPUI.addControl(ControlType::Number, "", "0", ControlColor::None, panel, generalCallback);
            ESPUI.addControl(ControlType::Min, "", "-1080", ControlColor::None, motorControls[unit + offset].idPos[n]);
            ESPUI.addControl(ControlType::Max, "", "1080", ControlColor::None, motorControls[unit + offset].idPos[n]);
        }

        motorControls[unit + offset].idUpdate = ESPUI.addControl(ControlType::Button, "", "Update", ControlColor::None, panel, btnUnitCallback);
    }
}

void createControlGroup()
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, "All units", "control", ControlColor::Peterriver, Control::noParent);

    controlAId = ESPUI.addControl(ControlType::Number, "", "0", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "-1080", ControlColor::None, controlAId);
    ESPUI.addControl(ControlType::Max, "", "1080", ControlColor::None, controlAId);

    controlBId = ESPUI.addControl(ControlType::Number, "", "0", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "-1080", ControlColor::None, controlBId);
    ESPUI.addControl(ControlType::Max, "", "1080", ControlColor::None, controlBId);

    ESPUI.addControl(ControlType::Button, "", "Update all", ControlColor::None, panel, btnControlCallback);
}

void createLimitsGroup()
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, "Limits", "Speed", ControlColor::Alizarin, Control::noParent);

    speedId = ESPUI.addControl(ControlType::Number, "", "2500", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "0", ControlColor::None, speedId);
    ESPUI.addControl(ControlType::Max, "", "10000", ControlColor::None, speedId);

    ESPUI.addControl(ControlType::Label, "", "Acceleration", ControlColor::None, panel);
    accelerationId = ESPUI.addControl(ControlType::Number, "", "1000", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "0", ControlColor::None, accelerationId);
    ESPUI.addControl(ControlType::Max, "", "100000", ControlColor::None, accelerationId);

    ESPUI.addControl(ControlType::Label, "", "Timed", ControlColor::None, panel);
    timedId = ESPUI.addControl(ControlType::Number, "", "5000", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "0", ControlColor::None, timedId);
    ESPUI.addControl(ControlType::Max, "", "60000", ControlColor::None, timedId);

    // dropdown
    modeId = ESPUI.addControl(ControlType::Select, "Select mode", "1", ControlColor::None, panel, generalCallback);
    // MUST MATCH TRANSITIONMODE ENUM
    ESPUI.addControl(ControlType::Option, "FIXED", "0", ControlColor::None, modeId);
    ESPUI.addControl(ControlType::Option, "ASAP", "1", ControlColor::None, modeId);
    ESPUI.addControl(ControlType::Option, "TIMED", "2", ControlColor::None, modeId);

    // dropdown
    directionId = ESPUI.addControl(ControlType::Select, "Select direction", "1", ControlColor::None, panel, generalCallback);
    // MUST MATCH TRANSITIONTIME ENUM
    ESPUI.addControl(ControlType::Option, "FIXED", "0", ControlColor::None, directionId);
    ESPUI.addControl(ControlType::Option, "CLOSEST", "1", ControlColor::None, directionId);
    ESPUI.addControl(ControlType::Option, "RANDOM", "2", ControlColor::None, directionId);
    ESPUI.addControl(ControlType::Option, "CW", "3", ControlColor::None, directionId);
    ESPUI.addControl(ControlType::Option, "CCW", "4", ControlColor::None, directionId);

    shuffleHandsId = ESPUI.addControl(ControlType::Switcher, "", "0", ControlColor::None, panel, generalCallback);

    ESPUI.addControl(ControlType::Button, "", "Update", ControlColor::None, panel, btnLimitsCallback);
}

void createLedGroup()
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, "LED", "", ControlColor::Emerald, Control::noParent);

    ledId = ESPUI.addControl(ControlType::Switcher, "", "0", ControlColor::None, panel, generalCallback);

    ESPUI.addControl(ControlType::Label, "", "Pulse", ControlColor::None, panel);
    pulseId = ESPUI.addControl(ControlType::Number, "", "0", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "0", ControlColor::None, pulseId);
    ESPUI.addControl(ControlType::Max, "", "1000", ControlColor::None, pulseId);
    ESPUI.addControl(ControlType::Button, "", "Start pulse", ControlColor::None, panel, btnLedCallback);
}

void createSetupGroup()
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, "Setup", "", ControlColor::Wetasphalt, Control::noParent);

    devicesId = ESPUI.addControl(ControlType::Label, "...", "Not scanned yet", ControlColor::None, panel);

    ESPUI.addControl(ControlType::Button, "", "Scan I2C", ControlColor::None, panel, [](Control *sender, int event)
                     {
        if (event != B_UP)
            return;

        uint8_t n = controller.scanI2C();
        const uint8_t* addrs = controller.addresses();

        if (n == 0) {
            ESPUI.updateLabel(devicesId, "No devices found");
            return;
        }

        String text;
        text.reserve(n * 24);
        text += String(n) + " device(s):<br>";
        for (uint8_t i = 0; i < n; i++) {
            char buf[24];
            snprintf(buf, sizeof(buf), "0x%02X (DIP %u)<br>", addrs[i], addrs[i] - 0x10);
            text += buf;
        }
        ESPUI.updateLabel(devicesId, text); });
}

void createDisplayGroup()
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, "Display", "", ControlColor::Wetasphalt, Control::noParent);

    displayId = ESPUI.addControl(ControlType::Number, "", "0", ControlColor::None, panel, generalCallback);
    ESPUI.addControl(ControlType::Min, "", "0", ControlColor::None, panel);
    ESPUI.addControl(ControlType::Max, "", "99", ControlColor::None, panel);

    ESPUI.addControl(ControlType::Button, "", "Update display", ControlColor::None, panel, btnDisplayCallback);
}

void createModeGroup()
{
    uint16_t panel = ESPUI.addControl(ControlType::Label, "Mode", "", ControlColor::Wetasphalt, Control::noParent);

    uint16_t select = ESPUI.addControl(ControlType::Select, "Select Title", "Initial Value", ControlColor::Alizarin, panel, selectCallback);
    ESPUI.addControl(ControlType::Option, "Manual", "M", ControlColor::Alizarin, select);
    ESPUI.addControl(ControlType::Option, "Clock - Digital", "D", ControlColor::Alizarin, select);
    ESPUI.addControl(ControlType::Option, "Clock - Analog", "A", ControlColor::Alizarin, select);
}

void setup()
{
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0);
#endif

    delay(3000);

    controller.init();

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    WiFi.setSleep(false);

    uint8_t timeout = 10;
    do
    {
        delay(500);
        Serial.print(".");
        timeout--;
    } while (timeout && WiFi.status() != WL_CONNECTED);

    Serial.println("\n\nWiFi parameters:");
    Serial.print("Mode: ");
    Serial.println(WiFi.getMode() == WIFI_AP ? "Station" : "Client");
    Serial.print("IP address: ");
    Serial.println(WiFi.getMode() == WIFI_AP ? WiFi.softAPIP() : WiFi.localIP());

    configTzTime(TZ_NL, "pool.ntp.org", "time.google.com");

    // Final product has 6 modules. (can be up to 32)
    createMotorGroup("Module 1", 0);
    createMotorGroup("Module 2", 1);
    createMotorGroup("Module 3", 2);
    createMotorGroup("Module 4", 3);
    createMotorGroup("Module 5", 4);
    createMotorGroup("Module 6", 5);

    createControlGroup();

    createLimitsGroup();
    createLedGroup();
    createSetupGroup();
    createDisplayGroup();
    createModeGroup();

    ESPUI.begin("Debug Panel");
}

void loop()
{

    if (WiFi.status() == WL_CONNECTED)
    {
        if (!wasConnected)
        {
            Serial.print("Connected, IP: ");
            Serial.println(WiFi.localIP());

            MDNS.end();
            if (MDNS.begin("clockclock"))
            {
                MDNS.addService("http", "tcp", 80);
                Serial.println("mDNS: http://clockclock.local");
            }
            wasConnected = true;
        }
        retryDelay = 10000;
    }
    else
    {
        wasConnected = false;
        if (millis() - lastAttempt > retryDelay)
        {
            lastAttempt = millis();
            Serial.printf("Reconnecting (next try in %lu s)\n", retryDelay / 1000);
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
            WiFi.setTxPower(WIFI_POWER_8_5dBm);
            WiFi.setSleep(false);
            retryDelay = min(retryDelay * 2, maxDelay);
        }
    }

    controller.update();
}