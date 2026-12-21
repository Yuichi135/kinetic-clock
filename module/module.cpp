#include <ArduinoLog.h>
#include "module.h"
#include "i2c.h"
#include "syncedClock.h"

using namespace Protocol;

Module *Module::_instance = nullptr;

Module::Module()
    : _dip(Pins::SWITCH_PINS, sizeof(Pins::SWITCH_PINS)),
      _led(Pins::LED_PIN),
      _motors{
          BKA30D(Pins::BKA30D_G_PINS, Pins::BKA30D_H_PINS),
          BKA30D(Pins::BKA30D_E_PINS, Pins::BKA30D_F_PINS),
          BKA30D(Pins::BKA30D_C_PINS, Pins::BKA30D_D_PINS),
          BKA30D(Pins::BKA30D_A_PINS, Pins::BKA30D_B_PINS)},
      _connected(false),
      _link(Wire1)
{
    randomSeed(rp2040.hwrand32());

    _dip.begin();
    _led.begin();

    _led.pulse(250);
    Log.infoln("Constructed module object");
}

void Module::init()
{
    _address = _dip.readValue() + 16; // Switches range from 0 - 31, I2C addresses below 0x08 are reserved

    pinMode(Pins::AX12017_RESET1_PIN, OUTPUT);
    pinMode(Pins::AX12017_RESET2_PIN, OUTPUT);
    digitalWrite(Pins::AX12017_RESET1_PIN, HIGH);
    digitalWrite(Pins::AX12017_RESET2_PIN, HIGH);

    setupI2C();
}

void Module::update()
{
    for (BKA30D &motor : _motors)
    {
        motor.run();
    }
}

void Module::setupI2C()
{
    _instance = this;
    delay(10);

    // Set I2C pins & address
    Wire1.setSDA(Pins::I2C_SDA_PIN);
    Wire1.setSCL(Pins::I2C_SCL_PIN);
    Wire1.begin(_address);
    Wire1.onReceive(onReceiveStatic);

    Log.infoln("Setup I2C");
}

void Module::onReceiveStatic(int bytes)
{
    if (!_instance)
        return;

    _instance->onReceive(bytes);
}

void Module::onReceive(int bytes)
{
    if (bytes < 1)
        return;

    if (!_connected)
    {
        _connected = true;
        _led.off();
    }

    switch (_link.receiveType())
    {
    case MessageType::Led:
        receiveAndHandle<LedCommand>();
        break;
    case MessageType::Targets:
        receiveAndHandle<TargetCommand>();
        break;
    case MessageType::SingleTarget:
        receiveAndHandle<SingleTargetCommand>();
        break;
    case MessageType::Limits:
        receiveAndHandle<LimitsCommand>();
        break;
    case MessageType::Behaviour:
        receiveAndHandle<BehaviourCommand>();
        break;
    case MessageType::Time:
        receiveAndHandle<TimeCommand>();
        break;
    case MessageType::Pattern:
        receiveAndHandle<PatternCommand>();
        break;
    default:
        Log.warningln("Received unknown command");
        break;
    }
}

template <typename Msg>
void Module::receiveAndHandle()
{
    Msg msg;
    if (_link.receive(msg))
        handle(msg);
}

void Module::handle(LedCommand cmd)
{
    Log.traceln(F("Received LED command: %T, %d"), cmd.on, cmd.pulseTime);
    if (!cmd.on)
    {
        _led.off();
        return;
    }

    if (cmd.pulseTime != 0)
        _led.pulse(cmd.pulseTime);
    else
        _led.on();
}

void Module::handle(TargetCommand cmd)
{
    Log.traceln(F("Received Target command: A1: %d, B1: %d, A2: %d, B2: %d, A3: %d, B3: %d, A4: %d, B4: %d"), cmd.positions[0].positionA, cmd.positions[0].positionB, cmd.positions[1].positionA, cmd.positions[1].positionB, cmd.positions[2].positionA, cmd.positions[2].positionB, cmd.positions[3].positionA, cmd.positions[3].positionB);

    if (_transitionMode == Protocol::TransitionTime::TIMED)
    {
        for (int i = 0; i < MOTOR_COUNT; i++)
        {
            _motors[i].moveTimed(cmd.positions[i].positionA, cmd.positions[i].positionB, _transitionTime);
        }
    }
    else
    {
        for (int i = 0; i < MOTOR_COUNT; i++)
        {
            _motors[i].moveTo(cmd.positions[i].positionA, cmd.positions[i].positionB);
        }
    }
}

void Module::handle(SingleTargetCommand cmd)
{
    Log.traceln(F("Received SingleTarget command: Motor %d - A: %d, B: %d"), cmd.motorIndex, cmd.target.positionA, cmd.target.positionB);

    if (_transitionMode == Protocol::TransitionTime::TIMED)
        _motors[cmd.motorIndex]
            .moveTimed(cmd.target.positionA, cmd.target.positionB, _transitionTime);
    else
        _motors[cmd.motorIndex].moveTo(cmd.target.positionA, cmd.target.positionB);
}

void Module::handle(LimitsCommand cmd)
{
    Log.traceln(F("Received Limits command: acceleration: %F, speed: %F, transition time: %u"), cmd.acceleration, cmd.speed, cmd.timeMs);
    _transitionTime = cmd.timeMs;

    for (BKA30D &motor : _motors)
    {
        motor.setLimits(cmd.speed, cmd.acceleration);
    }
}

void Module::handle(BehaviourCommand cmd)
{
    Log.traceln(F("Received Behaviour command: mode: %d, direction: %d, shuffle: %T"), static_cast<int>(cmd.transition), static_cast<int>(cmd.transitionDirection), cmd.shuffleHands);
    _transitionMode = cmd.transition;

    for (BKA30D &motor : _motors)
    {
        motor.setDirection(cmd.transitionDirection, cmd.shuffleHands);
        motor.setRamp(cmd.transition != TransitionTime::FIXED);
    }
}

void Module::handle(TimeCommand cmd)
{
    Log.traceln(F("Received Time command: H: %d, M: %d, S: %d"), cmd.hour, cmd.minute, cmd.second);

    SyncedClock::set(cmd.hour, cmd.minute, cmd.second);
}

void Module::handle(PatternCommand cmd)
{
    Log.traceln(F("Received Pattern command: %d"), static_cast<int>(cmd.pattern));

    _pattern = cmd.pattern;

    if (cmd.pattern == Pattern::ANALOG_CLOCK)
        updateMode(BKA30D::ANALOG_TO_POSITION);
    else
        updateMode(BKA30D::TARGET);
}

void Module::updateMode(BKA30D::Mode mode)
{
    for (BKA30D &motor : _motors)
    {
        motor.setMode(mode);
    }
}