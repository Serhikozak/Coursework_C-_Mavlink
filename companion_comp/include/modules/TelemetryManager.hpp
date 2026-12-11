#pragma once
#include "interfaces/IMavlinkTelemetry.hpp"

class TelemetryManager {
public:
    static bool verifySystemReady(const IMavlinkTelemetry& telemetry,
                                  int timeout_sec = 25 );
    
};