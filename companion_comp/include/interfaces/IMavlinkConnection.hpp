#pragma once
#include <string>

class IMavlinkConnection {
public:
    virtual ~IMavlinkConnection() = default;

    virtual bool connect(const std::string& port) = 0;
    virtual void disconnect() = 0;
    virtual void startIOLoop() = 0;        // Потік введення-виведення (читання/запис UART)
    virtual void startTelemetryLoop() = 0; // Потік аналізу телеметрії, EKF3 та Heartbeats
};