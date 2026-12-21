#ifndef PROTOCOL_H
#define PROTOCOL_H

namespace Protocol
{

    enum class MessageType : uint8_t
    {
        Ping,
        Mode,
        Targets,
        SingleTarget,
        Limits,
        Behaviour,
        Led,
        Time,
        Pattern,
    };

    enum class TransitionTime : uint8_t
    {
        FIXED,
        ASAP,
        TIMED,
    };

    enum class TransitionDirection : uint8_t
    {
        FIXED,
        CLOSEST,
        RANDOM,
        CW,
        CCW,
    };

    enum class Pattern : uint8_t
    {
        POSITION,
        ANALOG_CLOCK,
    };

    struct MotorPositions
    {
        int16_t positionA;
        int16_t positionB;
    };

    struct __attribute__((packed)) LimitsCommand
    {
        static constexpr MessageType ID = MessageType::Limits;

        float acceleration;
        float speed;
        uint16_t timeMs;
    };

    struct __attribute__((packed)) BehaviourCommand
    {
        static constexpr MessageType ID = MessageType::Behaviour;

        TransitionTime transition;
        TransitionDirection transitionDirection;
        bool shuffleHands;
    };

    struct __attribute__((packed)) TargetCommand
    {
        static constexpr MessageType ID = MessageType::Targets;

        MotorPositions positions[4];
    };

    struct __attribute__((packed)) SingleTargetCommand
    {
        static constexpr MessageType ID = MessageType::SingleTarget;

        uint8_t motorIndex;
        MotorPositions target;
    };

    struct __attribute__((packed)) LedCommand
    {
        static constexpr MessageType ID = MessageType::Led;
        bool on;
        uint16_t pulseTime;
    };

    struct __attribute__((packed)) TimeCommand
    {
        static constexpr MessageType ID = MessageType::Time;

        uint8_t hour;
        uint8_t minute;
        uint8_t second;
    };

    struct __attribute__((packed)) PatternCommand
    {
        static constexpr MessageType ID = MessageType::Pattern;

        Pattern pattern;
    };
};

#endif // PROTOCOL_H