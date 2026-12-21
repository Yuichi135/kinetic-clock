#ifndef BKA30D_H
#define BKA30D_H

#include <AccelStepper.h>
#include "pins.h"
#include "protocol.h"

using namespace Protocol;

class BKA30D
{
public:
    enum Mode
    {
        TARGET,
        CONTINUOUS,
        TARGET_CONTINUE,
        ANALOG_TO_POSITION,
        ANALOG_CRUISE,
    };

    BKA30D(const MotorPins internalPins, const MotorPins externalPins);

    void setLimits(float speed, float acceleration);
    void setDirection(TransitionDirection direction, bool shuffleHands);
    void normalizePositions();
    void setRamp(bool useRamp);
    void setMode(Mode mode);

    void moveTo(long *positions);
    void moveTo(long position);
    void moveTo(long positionA, long positionB);

    bool moveTimed(long position, long timeMs);
    bool moveTimed(long positionA, long positionB, long timeMs);

    void run();

private:
    AccelStepper stepperA;
    AccelStepper stepperB;

    static inline uint8_t _nextId = 0;
    const uint8_t _id;

    static constexpr long stepsPerRev = 4320;
    static constexpr float minuteSpeed = stepsPerRev / 3600.0;
    static constexpr float hourSpeed = minuteSpeed / 12;

    const uint defaultSpeed = 1500;
    const float defaultAcceleration = 500;

    const float V = 4000;
    const float A = 20000;

    uint _speed = defaultSpeed;
    float _acceleration = defaultAcceleration;

    TransitionDirection _direction = TransitionDirection::CLOSEST;
    bool _shuffleHands = false;
    Mode _mode = TARGET;
    bool _useRamp = true;

    Mode _prevMode = _mode;

    void setupMotor(AccelStepper &stepper, const MotorPins motorPins);
    void resetLimits(AccelStepper &stepper);
    void setSpeed(float speedA, float speedB);

    bool moveTimed(AccelStepper &stepper, long target, long ms);
    float moveTime(float d, float u, float a, float vm);

    void preprocessMove(long &positionA, long &positionB);
    long recalculateTarget(AccelStepper &stepper, long target);
};

#endif // BKA30D_H