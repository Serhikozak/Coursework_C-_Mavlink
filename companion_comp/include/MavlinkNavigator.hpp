#pragma once
#include "interfaces/IMavlinkFlight.hpp"
#include "MavlinkCore.hpp"

class MavlinkNavigator : public IMavlinkFlight {
private:
    MavlinkCore& core_;
    uint64_t getTimestampMs() const;

public:
    explicit MavlinkNavigator(MavlinkCore& core) : core_(core) {} 
     ~MavlinkNavigator() override = default;

    // 1. Базове керування та параметри (IMavlinkControl)
    virtual bool setMode(uint32_t mode) override;
    virtual bool armMotors() override;
    virtual bool takeoff(float altitude) override;
    virtual bool setParameter(const char* param_id, float value) override;

    // 2. Навігація: локальна та GPS (IMavlinkNavigation)
    virtual bool moveToLocalOffset(float north, float east, float down) override;
    virtual bool isTargetReached(float target_n, float target_e, float tolerance = 1.5f) override;
    virtual bool moveToGlobalWithAccel(int32_t lat, int32_t lon, float alt_relative, float max_speed, float accel) override;
    virtual bool flyTowardsGlobalFast(int32_t target_lat, int32_t target_lon, float alt_relative, float speed_mps) override;
    virtual bool patrolRoute(const std::vector<MavlinkConfig::GPS_Point>& route, float alt_relative, float speed_mps, int lap_count) override;
    virtual bool isGlobalTargetReached(int32_t target_lat, int32_t target_lon, float tolerance_m = 3.0f) override;
    
};