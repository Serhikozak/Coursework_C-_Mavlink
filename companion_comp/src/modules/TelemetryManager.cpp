#include "modules/TelemetryManager.hpp"
#include <chrono>
#include <thread>
#include <iostream>

bool TelemetryManager::verifySystemReady(const IMavlinkTelemetry& telemetry, int timeout_sec) {
    std::cout << "[SYSTEM] Очікування стабілізації фільтра EKF3 та GPS супутників..." << std::endl;
    int seconds_passed = 0;
    while (!telemetry.isEkfHealthy()) {
        if (seconds_passed >= timeout_sec) { 
            std::cerr << "[CRITICAL] Таймаут очікування стабілізації EKF3 та GPS супутників!" << std::endl;
            return false;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
        seconds_passed++;
       
    }
    std::cout << "[SUCCESS] Супутники синхронізовано. Робоча геопозиція готова." << std::endl;

    double start_lat = telemetry.getCurrentLat() / 10000000.0;
    double start_lon = telemetry.getCurrentLon() / 10000000.0;
    std::cout << "[TELEMETRY] Точка старту: Lat = " << start_lat << ", Lon = " << start_lon << std::endl;

    // Перевірка геозони України
    if (start_lat < 40.0 || start_lat > 55.0) {
        std::cerr << "[CRITICAL] Дрон злітає поза межами України! Широта: " << start_lat << std::endl;
        
        return false;
    }

    return true;    
}