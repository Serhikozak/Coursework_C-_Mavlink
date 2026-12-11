#pragma once

#include "MavlinkCore.hpp"
#include <memory>


class MavlinkVehicleFactory {
public:
    enum class TargetType {
        SITL_DOCKER,
        REAL_HARDWARE // На майбутнє для розширення архітектури
    };

    static std::unique_ptr<MavlinkCore> createVehicle(TargetType type) {
        switch (type) {
            case TargetType::SITL_DOCKER:
                return std::make_unique<MavlinkCore>();
            default:
                return nullptr;
        }
    }
};