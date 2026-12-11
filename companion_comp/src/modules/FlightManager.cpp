#include "modules/FlightManager.hpp"
#include "MavlinkConfig.hpp"
#include <iostream>
#include <vector>
#include <thread>
#include <chrono>

bool FlightManager::executePatrolMission(IMavlinkFlight& flight, IMavlinkTelemetry& telemetry) {
    // 1. Початковий зліт (виконується один раз при старті)
    std::cout << "[FLIGHT] Переведення в режим GUIDED та армінг моторів..." << std::endl;
    if (!flight.setMode(MavlinkConfig::MODE_GUIDED)) {
        std::cerr << "[CRITICAL] Не вдалося встановити режим GUIDED!" << std::endl;
        return false;
    }   
    std::this_thread::sleep_for(std::chrono::seconds(1));

    //bool armed = false;
    //for (int attempt = 1; attempt <= 5; ++attempt) {
    //    if (flight.armMotors()) {
    //        armed = true;
    //        break;
    //    }
    //    std::cout << "[FLIGHT] Очікування завершення перевірок PreArm (спроба " << attempt << "/5)..." << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(2));
    //}
    //if (!armed) return false;
    if (!flight.armMotors()) {
        std::cerr << "[CRITICAL] Не вдалося армувати мотори!" << std::endl;
        return false;
    }

    std::cout << "[FLIGHT] Зліт на висоту " << MavlinkConfig::TARGET_ALTITUDE_M << " м..." << std::endl;
    if (!flight.takeoff(MavlinkConfig::TARGET_ALTITUDE_M)) return false;

    while (telemetry.getCurrentAltitude() < (MavlinkConfig::TARGET_ALTITUDE_M - 2.0f)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    std::cout << "[SUCCESS] Робочу висоту набрано." << std::endl;

    // Скидаємо старі прапорці перед першим очікуванням цілі
    telemetry.clearDynamicTargetFlag();

    // 2. Головний цикл автономного перенацілювання «на льоту»
    while (true) {
        std::cout << "\n[MISSION] Очікування координат цілі від оператора (QGC)..." << std::endl;
        int32_t patrol_lat = 0;
        int32_t base_lon = 0;
        float base_alt = 0.0f;

        while (true) {
            if (telemetry.hasNewDynamicTarget()) {
                int32_t t_lat = 0, t_lon = 0;
                float t_alt = 0.0f;
                telemetry.getDynamicTarget(t_lat, t_lon, t_alt);

                bool far_enough = !flight.isGlobalTargetReached(t_lat, t_lon, 50.0f);
                bool not_absurd = flight.isGlobalTargetReached(t_lat, t_lon, 50000.0f);

                if (far_enough && not_absurd) {
                    patrol_lat = t_lat;
                    base_lon = t_lon;
                    base_alt = t_alt;
                    std::cout << "[MISSION] Отримано нову координату! Перехоплюємо керування..." << std::endl;
                    telemetry.clearDynamicTargetFlag(); // Забрали ціль — одразу скидаємо прапорець
                    break;
                }
                telemetry.clearDynamicTargetFlag();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }

        // 3. Розрахунок 8-точкового маршруту навколо нової цілі
        int32_t d_lat = 18000;
        int32_t d_lon = 27000;
        std::vector<MavlinkConfig::GPS_Point> patrol_route = {
            {patrol_lat + d_lat, base_lon - d_lon},
            {patrol_lat + d_lat, base_lon + d_lon},
            {patrol_lat - d_lat, base_lon + d_lon},
            {patrol_lat - d_lat, base_lon - d_lon},
            {patrol_lat + d_lat, base_lon + d_lon},
            {patrol_lat,         base_lon},
            {patrol_lat - d_lat, base_lon - d_lon},
            {patrol_lat,         base_lon}
        };

        int32_t entry_lat = patrol_route[0].lat;
        int32_t entry_lon = patrol_route[0].lon;
        bool target_changed = false;

        // 4. Двоетапний підліт (переривається миттєво, якщо під час підльоту клікнули іншу ціль)
        std::cout << "[MISSION] Етап 1: Швидкий підліт до зони патрулювання..." << std::endl;
        int debug_counter = 0;
        while (!flight.isGlobalTargetReached(entry_lat, entry_lon, 100.0f)) {
            if (telemetry.hasNewDynamicTarget()) {
                target_changed = true;
                break;
            }
            flight.flyTowardsGlobalFast(entry_lat, entry_lon, MavlinkConfig::TARGET_ALTITUDE_M, 16.0f);
            
            if (++debug_counter % 3 == 0) {
                std::cout << "[SPEED_DEBUG] Ціль: 16.0 м/с | Реальна швидкість: " 
                          << telemetry.getCurrentGroundSpeed() << " м/с" << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }

        if (target_changed) {
            std::cout << "[MISSION] Ціль змінено під час швидкого підльоту! Перерахунок..." << std::endl;
            continue;
        }

        std::cout << "[MISSION] Етап 2: Плавний вихід на точку входу..." << std::endl;
        while (!flight.isGlobalTargetReached(entry_lat, entry_lon, 5.0f)) {
            if (telemetry.hasNewDynamicTarget()) {
                target_changed = true;
                break;
            }
            flight.moveToGlobalWithAccel(entry_lat, entry_lon, MavlinkConfig::TARGET_ALTITUDE_M, 7.0f, 3.5f);
            std::cout << "[BRAKE_DEBUG] Гальмування... Поточна швидкість: " 
                      << telemetry.getCurrentGroundSpeed() << " м/с" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        if (target_changed) {
            std::cout << "[MISSION] Ціль змінено під час гальмування! Перерахунок..." << std::endl;
            continue;
        }

        // Очищаємо можливі дублікати перед запуском патрулювання
        telemetry.clearDynamicTargetFlag();

        // 5. Патрулювання маршруту (переривається зсередини MavlinkNavigator::patrolRoute при новій цілі)
        std::cout << "[MISSION] Початок патрулювання (2 кола)..." << std::endl;
        bool completed = flight.patrolRoute(patrol_route, MavlinkConfig::TARGET_ALTITUDE_M, 8.0f, 2);

        if (!completed && telemetry.hasNewDynamicTarget()) {
            std::cout << "[MISSION] Перемикання на нову ціль «на льоту»!" << std::endl;
            continue; // Повертаємось на початок while(true) без RTL
        }

        // Якщо всі 2 кола завершено і нових цілей не було — повернення додому (RTL)
        std::cout << "[FLIGHT] Патрулювання завершено. Повернення на базу (RTL)..." << std::endl;
        flight.setMode(MavlinkConfig::MODE_RTL);
        break;
    }

    std::this_thread::sleep_for(std::chrono::seconds(5));
    return true;
}