#include "BKA30D.h"
#include "syncedClock.h"
#include <ArduinoLog.h>

BKA30D::BKA30D(const MotorPins internalPins, const MotorPins externalPins) : _id(_nextId++)
{
    setupMotor(stepperA, internalPins);
    setupMotor(stepperB, externalPins);

    stepperB.setPinsInverted(true, false, false); // External motor is reversed
    Log.infoln("Constructed BKA30D object");
}

void BKA30D::setupMotor(AccelStepper &stepper, const MotorPins motorPins)
{
    stepper = AccelStepper(AccelStepper::DRIVER, motorPins.stepPin, motorPins.dirPin);
    resetLimits(stepper);
}

void BKA30D::setLimits(float speed, float acceleration)
{
    Log.traceln(F("Setting motor limits: speed: %D, acc: %D"), speed, acceleration);
    _speed = speed;
    _acceleration = acceleration;
}

void BKA30D::setDirection(TransitionDirection direction, bool shuffleHands)
{
    Log.traceln(F("Setting direction: dir: %d  shuffle: %T"), static_cast<int>(direction), shuffleHands);
    _direction = direction;
    _shuffleHands = shuffleHands;
}

void BKA30D::resetLimits(AccelStepper &stepper)
{
    stepper.setMaxSpeed(_speed);
    stepper.setAcceleration(_acceleration);
}

void BKA30D::setRamp(bool useRamp)
{
    Log.traceln(F("Setting ramp: %T"), useRamp);
    _useRamp = useRamp;
}

void BKA30D::setMode(Mode mode)
{
    Log.traceln(F("Setting mode: %d"), static_cast<int>(mode));
    switch (mode)
    {
    case ANALOG_TO_POSITION:
    {
        uint32_t timeInSec = SyncedClock::now();
        uint16_t hourPos = (timeInSec % 43200) / 10;
        uint16_t minutePos = (timeInSec % 3600) * stepsPerRev / 3600;
        moveTimed(minutePos, hourPos, 5000 + (1000 / minuteSpeed / 4 * _id)); // Slightly stagger to reduce noise
        break;
    }
    case ANALOG_CRUISE:
        setSpeed(minuteSpeed, hourSpeed);
    default:
        break;
    }

    _mode = mode;
}

void BKA30D::moveTo(long *positions)
{
    moveTo(positions[0], positions[1]);
}

void BKA30D::moveTo(long position)
{
    moveTo(position, position);
}

void BKA30D::moveTo(long positionA, long positionB)
{
    setMode(TARGET);
    resetLimits(stepperA);
    resetLimits(stepperB);

    preprocessMove(positionA, positionB);

    stepperA.moveTo(positionA);
    stepperB.moveTo(positionB);
}

bool BKA30D::moveTimed(long position, long timeMs)
{
    return moveTimed(position, position, timeMs);
}

bool BKA30D::moveTimed(long positionA, long positionB, long timeMs)
{
    setMode(TARGET);
    preprocessMove(positionA, positionB);
    return (moveTimed(stepperA, positionA, timeMs) | moveTimed(stepperB, positionB, timeMs));
}

float BKA30D::moveTime(float d, float u, float a, float vm)
{
    if (d < u * fabsf(u) / (2 * a))
    {
        d = -d;
        u = -u;
    }
    float peak = sqrtf(fmaxf(0, a * d + u * u / 2));
    float vp = fminf(vm, peak);
    float t = (fabsf(vp - u) + vp) / a;

    if (peak > vm)
    {
        float cruise = d - (2 * vp * vp - u * u) / (2 * a);
        t += fmaxf(0, cruise) / vp;
    }
    return t;
}

bool BKA30D::moveTimed(AccelStepper &stepper, long target, long ms)
{
    float dist = target - stepper.currentPosition();
    float d = fabsf(dist);
    float v = stepper.speed();
    float u = d == 0 ? fabsf(v) : (dist > 0 ? v : -v);
    float T = fmaxf(ms, 0) / 1000.0f;

    if (d == 0 && v == 0)
    {
        stepper.moveTo(target);
        return true;
    }

    float acc = A, speed = V;
    bool inTime = moveTime(d, u, A, V) <= T + 0.001f;

    if (inTime)
    {
        float lo = 0, hi = A;
        for (int i = 0; i < 16; i++)
        {
            float mid = (lo + hi) / 2;
            if (moveTime(d, u, mid, V) <= T)
                hi = mid;
            else
                lo = mid;
        }
        acc = fminf(A, fmaxf(1, 1.125f * hi));

        lo = fminf(V, fmaxf(fabsf(v), 1));
        hi = V;
        for (int i = 0; i < 16; i++)
        {
            float mid = (lo + hi) / 2;
            if (moveTime(d, u, acc, mid) <= T + 0.0005f)
                hi = mid;
            else
                lo = mid;
        }
        speed = hi;
    }
    speed = fminf(V, fmaxf(speed, fmaxf(fabsf(v), 1)));

    stepper.setAcceleration(acc);
    stepper.setMaxSpeed(speed);
    stepper.moveTo(target);
    return inTime;
}

void BKA30D::run()
{
    switch (_mode)
    {
    case Mode::ANALOG_TO_POSITION:
        if (stepperA.distanceToGo() == 0 && stepperB.distanceToGo() == 0)
        {
            setMode(ANALOG_CRUISE);
        }
    case Mode::TARGET:
        if (_useRamp)
        {
            stepperA.run();
            stepperB.run();
        }
        else
        {
            stepperA.runSpeedToPosition();
            stepperB.runSpeedToPosition();
        }
        break;
    case Mode::ANALOG_CRUISE:
    case Mode::CONTINUOUS:
        stepperA.runSpeed();
        stepperB.runSpeed();
        break;
    }

    _prevMode = _mode;
}

// Occasionally reset 0 to limit overflow
void BKA30D::normalizePositions()
{
    Log.traceln("Normalizing motor positions");
    if (stepperA.distanceToGo() == 0)
        stepperA.setCurrentPosition(stepperA.currentPosition() % stepsPerRev);

    if (stepperB.distanceToGo() == 0)
        stepperB.setCurrentPosition(stepperB.currentPosition() % stepsPerRev);
}

// FIX wrap or no wrap
long BKA30D::recalculateTarget(AccelStepper &stepper, long target)
{
    TransitionDirection direction = _direction;

    if (direction == TransitionDirection::RANDOM)
        direction = random(2) ? TransitionDirection::CW : TransitionDirection::CCW;

    long position = stepper.currentPosition();
    long delta = (target - position) % stepsPerRev;

    switch (direction)
    {
    case TransitionDirection::CLOSEST:
        if (delta > stepsPerRev / 2)
            delta -= stepsPerRev;
        else if (delta < -stepsPerRev / 2)
            delta += stepsPerRev;
        break;
    case TransitionDirection::CW:
        if (delta < 0)
            delta += stepsPerRev;
        break;
    case TransitionDirection::CCW:
        if (delta > 0)
            delta -= stepsPerRev;
        break;
    default:
    // case TransitionDirection::RANDOM:
    case TransitionDirection::FIXED:
        return target;
    }

    return position + delta;
}

void BKA30D::preprocessMove(long &positionA, long &positionB)
{
    if (_shuffleHands && random(2))
    {
        std::swap(positionA, positionB);
        Log.traceln("Swapped hand positions");
    }

    positionA = recalculateTarget(stepperA, positionA);
    positionB = recalculateTarget(stepperB, positionB);
}

void BKA30D::setSpeed(float speedA, float speedB)
{
    Log.traceln(F("Setting motorspeed. A: %D, B: %D"), speedA, speedB);
    stepperA.setSpeed(speedA);
    stepperB.setSpeed(speedB);
}