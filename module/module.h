#ifndef MODULE_H
#define MODULE_H

#include "dipswitch.h"
#include "led.h"
#include "BKA30D.h"
#include "i2c.h"
#include "protocol.h"

class Module
{
public:
    Module();
    void init();
    void update();

    void updateMode(BKA30D::Mode mode);

private:
    Dipswitch _dip;
    Led _led;

    static constexpr size_t MOTOR_COUNT = 4;
    BKA30D _motors[MOTOR_COUNT];

    Protocol::TransitionTime _transitionMode;
    uint16_t _transitionTime;
    Protocol::Pattern _pattern;

    uint _address;
    bool _connected;

    Protocol::I2CLink _link;
    static Module *_instance;
    static void onReceiveStatic(int bytes);

    void setupI2C();
    void onReceive(int bytes);
    template <typename Msg>
    void receiveAndHandle();
    void handle(Protocol::LedCommand cmd);
    void handle(Protocol::TargetCommand cmd);
    void handle(Protocol::SingleTargetCommand cmd);
    void handle(Protocol::LimitsCommand cmd);
    void handle(Protocol::BehaviourCommand cmd);
    void handle(Protocol::TimeCommand cmd);
    void handle(Protocol::PatternCommand cmd);
};

#endif // MODULE_H