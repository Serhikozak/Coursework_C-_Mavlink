#include "MavlinkVehicleFactory.hpp"
#include "MavlinkConfig.hpp"
#include "modules/ConnectionManager.hpp"
#include "modules/TelemetryManager.hpp"
#include "modules/FlightManager.hpp"
#include "MavlinkNavigator.hpp"
#include <iostream>
#include <thread>
#include <vector>

int main() {
    std::cout << "[SYSTEM] Запуск автономного GPS клієнта місії патрулювання..." << std::endl;
    auto drone = MavlinkVehicleFactory::createVehicle(MavlinkVehicleFactory::TargetType::SITL_DOCKER);
    if (!drone) {
        std::cerr << "[CRITICAL] Не вдалося створити екземпляр транспортного засобу!" << std::endl;
        return 1;
    }

    // Отримуємо 3 вузькі інтерфейси напряму
    IMavlinkConnection& connection = *drone;
    IMavlinkTelemetry&  telemetry  = *drone;
    MavlinkNavigator    navigator(*drone);
    
    if (!ConnectionManager::setupConnection(*drone, MavlinkConfig::DEFAULT_SERIAL_PORT)) {
        std::cerr << "[CRITICAL] Не вдалося встановити з'єднання та запустити фонові потоки!" << std::endl;
        return 1;
    }

    if (!TelemetryManager::verifySystemReady(*drone, 45)) {
        std::cerr << "[CRITICAL] Система не готова до виконання місії!" << std::endl;
        connection.disconnect();
        return 1;
    }

    // 3. Модуль польоту та місії (IMavlinkFlight + IMavlinkTelemetry)
    FlightManager::executePatrolMission(navigator, *drone);

    connection.disconnect();
    std::cout << "[SYSTEM] Програму успішно завершено." << std::endl;
    return 0;
}