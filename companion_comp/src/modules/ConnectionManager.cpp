#include "modules/ConnectionManager.hpp"
#include <iostream>
#include <thread>
#include <chrono>

bool ConnectionManager::setupConnection(IMavlinkConnection& conn, const std::string& port) {
    if (!conn.connect(port)) {
        std::cerr << "[CRITICAL] Не вдалося підключитися до порту: " << port << std::endl;
        return false;
    }

    conn.startIOLoop();
    conn.startTelemetryLoop();
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    std::cout << "[SYSTEM] З'єднання встановлено, фонові потоки запущено." << std::endl;
    return true;
}