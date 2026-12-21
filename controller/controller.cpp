#include "controller.h"
#include "Wire.h"
#include "Arduino.h"
#include "i2c.h"
#include "digit.h"

#ifndef I2C_SDA
#define I2C_SDA SDA
#endif
#ifndef I2C_SCL
#define I2C_SCL SCL
#endif

Controller::Controller() : _i2cLink(Wire), _deviceCount(0), _mode(MANUAL), _lastDisplayTime({})
{
}

void Controller::init()
{
    Serial.println("Initializing controller...");
    Wire.begin(I2C_SDA, I2C_SCL);
    scanI2C();
}

void Controller::update()
{
    if (_mode == MANUAL)
        return;

    tm now;
    if (!getLocalTime(&now, 100))
    {
        Serial.println("Failed to obtain time");
        return;
    }

    int hour = now.tm_hour;
    int minute = now.tm_min;
    int second = now.tm_sec;

    switch (_mode)
    {
    case DIGITAL_CLOCK:

        if (now.tm_hour == _lastDisplayTime.tm_hour && now.tm_min == _lastDisplayTime.tm_min)
            return;

        Serial.println("Updating display for digital clock mode");

        showDigit(hour, 0);
        showDigit(minute, 1);
        break;
    }

    _lastDisplayTime = now;
}

uint8_t Controller::scanI2C()
{
    Serial.println("Scanning...");
    _deviceCount = 0;
    for (uint8_t i = 0; i < _maxDevices; ++i)
    {
        _addresses[i] = 0;
    }

    for (uint8_t addr = 0x10; addr <= 0x78; addr++)
    {
        Wire.beginTransmission(addr);
        uint8_t err = Wire.endTransmission();
        if (err == 0)
        {
            Serial.printf("Found 0x%02X", addr);
            // I only have 6 modules as of now, addresses SHOULD be 0x10-0x16 (0-6 on dip)
            if (_deviceCount >= _maxDevices)
                continue;

            _addresses[_deviceCount++] = addr;
            Serial.printf(" (added to list, total %d)\n", _deviceCount);
        }
        else if (err != 2)
            Serial.printf("Error %u at 0x%02X\n", err, addr);
    }
    Serial.printf("Found %d devices\n", _deviceCount);

    return _deviceCount;
}

// position 0 = left half, position 1 = right half
void Controller::showDigit(uint8_t digit, uint8_t position)
{
    uint8_t firstDigit = digit / 10;
    uint8_t lastDigit = digit % 10;

    // THIS ASSUMES ADDRESSES ARE IN ORDER
    // 0x10 - 0x13 (front view)
    // 0x11 - 0x14
    // 0x12 - 0x15
    for (uint8_t i = 0; i < 6; i++)
    {
        uint8_t moduleAddress = (position == 0) ? _addresses[i / 2] : _addresses[i / 2 + 3];
        if (moduleAddress == 0)
        {
            Serial.println("Missing modules, can't send message");
            continue;
        }

        Protocol::SingleTargetCommand cmd;
        cmd.motorIndex = i % 2;
        cmd.target.positionA = digits[firstDigit][i][0] * microsteps;
        cmd.target.positionB = digits[firstDigit][i][1] * microsteps;

        Serial.printf("Sending digit %d to motor %d on address 0x%02X: A=%d, B=%d\n", firstDigit, i, moduleAddress, cmd.target.positionA, cmd.target.positionB);
        _i2cLink.send(moduleAddress, cmd);

        cmd.motorIndex = i % 2 + 2;
        cmd.target.positionA = digits[lastDigit][i][0] * microsteps;
        cmd.target.positionB = digits[lastDigit][i][1] * microsteps;

        Serial.printf("Sending digit %d to motor %d on address 0x%02X: A=%d, B=%d\n", lastDigit, i, moduleAddress, cmd.target.positionA, cmd.target.positionB);
        _i2cLink.send(moduleAddress, cmd);
    }
}

void Controller::setMode(DisplayMode mode)
{
    _mode = mode;

    tm now;
    if (!getLocalTime(&now, 100))
    {
        Serial.println("Failed to obtain time");
        return;
    }

    switch (mode)
    {
    case DisplayMode::ANALOG_CLOCK:
        sendToAll(Protocol::TimeCommand{static_cast<uint8_t>(now.tm_hour), static_cast<uint8_t>(now.tm_min), static_cast<uint8_t>(now.tm_sec)});
        sendToAll(Protocol::PatternCommand{Pattern::ANALOG_CLOCK});
        break;
    case DisplayMode::DIGITAL_CLOCK:
        // Force fresh display update
        _lastDisplayTime = {};
        sendToAll(Protocol::PatternCommand{Pattern::POSITION});
        break;
    default:
        sendToAll(Protocol::PatternCommand{Pattern::POSITION});
        break;
    }
}