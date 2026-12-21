#ifndef SYNCEDCLOCK_H
#define SYNCEDCLOCK_H

#include <chrono>

class SyncedClock
{
public:
    static int now()
    { // Seconds since 00:00
        uint32_t elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                               std::chrono::steady_clock::now() - takenAt)
                               .count();
        return (timestamp + elapsed) % 86400;
    }

private:
    friend class Module;
    static void set(uint16_t h, uint16_t m, uint16_t s)
    {
        timestamp = h * 3600 + m * 60 + s;
        takenAt = std::chrono::steady_clock::now();
    }

    inline static uint32_t timestamp = 0;
    inline static std::chrono::steady_clock::time_point takenAt;
};

#endif // SYNCEDCLOCK_H