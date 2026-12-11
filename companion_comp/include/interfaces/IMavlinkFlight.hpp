#pragma once
#include <string>
#include <cstdint>
#include <vector>

namespace MavlinkConfig {
    struct GPS_Point;
}

class IMavlinkFlight {
public:
    virtual ~IMavlinkFlight() = default;

    // 1. Базове керування та параметри (IMavlinkControl)
    virtual bool setMode(uint32_t mode) = 0;
    virtual bool armMotors() = 0;
    virtual bool takeoff(float altitude) = 0;
    virtual bool setParameter(const char* param_id, float value) = 0;

    // 2. Навігація: локальна та GPS (IMavlinkNavigation)
    virtual bool moveToLocalOffset(float north, float east, float down) = 0;
    virtual bool isTargetReached(float target_n, float target_e, float tolerance = 1.5f) = 0;
    virtual bool moveToGlobalWithAccel(int32_t lat, int32_t lon, float alt_relative, float max_speed, float accel) = 0;
    virtual bool flyTowardsGlobalFast(int32_t target_lat, int32_t target_lon, float alt_relative, float speed_mps) = 0;
    virtual bool patrolRoute(const std::vector<MavlinkConfig::GPS_Point>& route, float alt_relative, float speed_mps, int lap_count) = 0;
    virtual bool isGlobalTargetReached(int32_t target_lat, int32_t target_lon, float tolerance_m = 3.0f) = 0;
};