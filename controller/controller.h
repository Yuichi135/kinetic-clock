#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "i2c.h"
#include "time.h"
#include <Arduino.h>

using namespace Protocol;

class Controller
{
public:
    enum DisplayMode
    {
        DIGITAL_CLOCK,
        ANALOG_CLOCK,
        MANUAL
    };

    static constexpr uint microsteps = 12;

    Controller();
    void init();
    void update();

    template <typename T>
    void sendToAll(const T &msg)
    {
        for (uint8_t i = 0; i < _deviceCount; i++)
        {
            Serial.printf("Sending message to: 0x%02X\n", _addresses[i]);
            if (!_i2cLink.send(_addresses[i], msg))
                Serial.printf("Failed to send message to device 0x%02X\n", _addresses[i]);
        }
    }

    template <typename T>
    void send(const T &msg, int modulePos)
    {
        if (modulePos > _maxDevices)
            return;

        Serial.printf("Sending message to: 0x%02X\n", _addresses[modulePos]);
        if (!_i2cLink.send(_addresses[modulePos], msg))
            Serial.printf("Failed to send message to device 0x%02X\n", _addresses[modulePos]);
    }

    const uint8_t* addresses() const { return _addresses; }
    uint8_t scanI2C();

    void showDigit(uint8_t digit, uint8_t position);
    void setMode(DisplayMode mode);

private:
    static constexpr uint8_t _maxDevices = 6;

    I2CLink _i2cLink;
    uint8_t _deviceCount;
    uint8_t _addresses[_maxDevices];

    DisplayMode _mode;
    tm _lastDisplayTime;
};

#endif // CONTROLLER_H