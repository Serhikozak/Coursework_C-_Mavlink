#pragma once
#include "interfaces/IMavlinkFlight.hpp"
#include "interfaces/IMavlinkTelemetry.hpp"

class FlightManager {
    public:
        static bool executePatrolMission(IMavlinkFlight& flight, IMavlinkTelemetry& telemetry);
}; 