#pragma once
#include <cstdint>

class IMavlinkTelemetry {
public:
    virtual float getCurrentAltitude() const = 0;
    virtual float getCurrentGroundSpeed() const = 0;
    virtual int32_t getCurrentLat() const = 0;
    virtual int32_t getCurrentLon() const = 0;
    virtual bool isEkfHealthy() const = 0;

    virtual bool hasNewDynamicTarget() const = 0;
    virtual void getDynamicTarget(int32_t& out_lat, int32_t& out_lon, float& out_alt) const = 0;
    virtual void clearDynamicTargetFlag() = 0;
};
