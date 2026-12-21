#include <Arduino.h>
#include <ArduinoLog.h>
#include "module.h"

Module module;

void setup()
{
    Serial.begin(115200);
    Log.begin(LOG_LEVEL_WARNING, &Serial); // Logging unfortunatly can cause bugs, as it shares the serial line

    module.init();
}

void loop()
{
    module.update();

    if (Serial.available()) // temp
    {
        switch (Serial.read())
        {
        case '1':
            module.updateMode(BKA30D::Mode::TARGET);
            break;
        case '2':
            module.updateMode(BKA30D::Mode::CONTINUOUS);
            break;
        case '3':
            module.updateMode(BKA30D::Mode::ANALOG_TO_POSITION);
            break;
        }
    }
}