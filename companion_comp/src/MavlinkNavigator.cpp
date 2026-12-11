#include "MavlinkNavigator.hpp"
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>

uint64_t MavlinkNavigator::getTimestampMs() const {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

bool MavlinkNavigator::setMode(uint32_t mode) {
    if (core_.getCurrentMode() == mode) {
        return true;
    }

    // Якщо дрон стоїть на землі після попередньої місії в RTL (6) — спершу скидаємо в STABILIZE (0)
    uint32_t curr = core_.getCurrentMode();
    if (!core_.isArmed() && curr != MavlinkConfig::MODE_RTL || curr == 9) {
        mavlink_message_t reset_msg;
        mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &reset_msg,
            MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
            176, 0, 1.0f, 0.0f, 0, 0, 0, 0, 0); // 0 = STABILIZE
        core_.sendMavlinkMessage(&reset_msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    mavlink_message_t msg;
    mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
        176, 0,
        1.0f, static_cast<float>(mode), 0, 0, 0, 0, 0);

    uint64_t t0 = getTimestampMs();
    while (getTimestampMs() - t0 < 7000) {
        if (core_.getCurrentMode() == mode) {
            return true;
        }
        core_.sendMavlinkMessage(&msg);
        if (core_.waitForAck(176, 500)) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

    }
    if (core_.getCurrentMode() == mode) {
        return true;
    }
    std::cerr << "[ERROR] Таймаут зміни режиму! Поточний режим: " << core_.getCurrentMode() << std::endl;
    return false;
}
bool MavlinkNavigator::armMotors() {
    if (core_.isArmed()) return true;
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(
        MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg, 
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP, 
            400, 0, 1.0f, 0, 0, 0, 0, 0, 0);
    core_.sendMavlinkMessage(&msg);
    if (core_.waitForAck(400, 2000) || core_.isArmed()) return true;
    uint64_t t0 = getTimestampMs();
    while (getTimestampMs() - t0 < 7000) {
        if (core_.isArmed()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::cout << "[WARN] Таймаут очікування HEARTBEAT ARMED, пробуємо виконати takeoff..." << std::endl;
    return true;
}

bool MavlinkNavigator::takeoff(float altitude) {
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP, 22, 0, 0, 0, 0, 0, 0, 0, altitude);

    mavlink_message_t arm_msg;
    mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &arm_msg,
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP, 400, 0, 1.0f, 0, 0, 0, 0, 0, 0);

    uint64_t t0 = getTimestampMs();
    while (getTimestampMs() - t0 < 45000) { // 45 секунд із запасом на фрізи Docker SITL
        if (core_.getCurrentAltitude() > 1.5f) {
            return true;
        }

        // Якщо автопілот зробив авто-дізарм — шлемо легкий неблокуючий пакет армінгу без 5-сек паузи
        if (!core_.isArmed()) {
            core_.sendMavlinkMessage(&arm_msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        core_.sendMavlinkMessage(&msg);
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    std::cerr << "[ERROR] Дрон не почав набір висоти після команди TAKEOFF!" << std::endl;
    return false;
}

bool MavlinkNavigator::setParameter(const char* param_id, float value) {
    mavlink_message_t msg;
    char id_buf[16] = {0};
    strncpy(id_buf, param_id, 16);

    mavlink_msg_param_set_pack(
        MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
            id_buf, value, MAV_PARAM_TYPE_REAL32
    );
    core_.sendMavlinkMessage(&msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    return true;
}

bool MavlinkNavigator::isTargetReached(float target_n, float target_e, float tolerance) {
    // Рахуємо дельту між ціллю та поточною координатою дрона
    float delta_n = target_n - core_.getLocalPosX();
    float delta_e = target_e - core_.getLocalPosY();
    // Гіпотенуза (відстань за прямою лінією)
    float distance = std::sqrt(delta_n * delta_n + delta_e * delta_e);
    return (distance <= tolerance);
}

bool MavlinkNavigator::moveToLocalOffset(float north, float east, float down) {
    mavlink_message_t msg;
    mavlink_msg_set_position_target_local_ned_pack(
        MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        getTimestampMs(), MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
        MAV_FRAME_LOCAL_NED,
        0b0000111111111000,
        north, east, down,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    core_.sendMavlinkMessage(&msg);
    return true;
}

bool MavlinkNavigator::moveToGlobalWithAccel(int32_t lat, int32_t lon, float alt_relative, float max_speed, float accel) {
    mavlink_message_t msg;
    core_.setLastCommandedTarget(lat, lon);
    // Зміна динаміки швидкості автопілота
    mavlink_msg_set_position_target_global_int_pack(
        MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        static_cast<uint32_t>(getTimestampMs()),
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
        MAV_FRAME_GLOBAL_RELATIVE_ALT,       // Робота в глобальній системі
        0b0000111111111000,         // Маска: керуємо тільки Lat/Lon/Alt
        lat, lon, alt_relative,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
    );
    core_.sendMavlinkMessage(&msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
        178, 0, 1.0f, max_speed, accel, 0, 0, 0, 0
    );
    core_.sendMavlinkMessage(&msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    return true;
}

bool MavlinkNavigator::patrolRoute(const std::vector<MavlinkConfig::GPS_Point>& route, 
                                    float alt_relative, float speed_mps, int lap_count) {
    if (route.empty()) return false;

    std::cout << "\n[ROUTE_ENGINE] Запуск патрулювання маршруту. Точок: " << route.size() 
              << " | Кількість обходів: " << lap_count << std::endl;

    // Зовнішній цикл відповідає за кількість повних обходів (кіл маршруту)
    for (int lap = 1; lap <= lap_count; ++lap) {
        std::cout << "\n\033[1;35m--- ЗАПУСК КОЛА МАРШРУТУ № " << lap << " з " << lap_count << " ---\033[0m" << std::endl;

        // Внутрішній цикл іде строго по черзі по кожній точці масиву
        for (size_t i = 0; i < route.size(); ++i) {
            int32_t t_lat = route[i].lat;
            int32_t t_lon = route[i].lon;

            std::cout << "[ROUTE] Політ до точки " << (i + 1) << "/" << route.size() 
                      << " (Lat: " << (t_lat / 10000000.0) << " | Lon: " << (t_lon / 10000000.0) << ") зі швидкістю " << speed_mps << " м/с" << std::endl;

            // Відправляємо дрон на поточну точку маршруту (прискорення ставимо стандартне 3.5)
            moveToGlobalWithAccel(t_lat, t_lon, alt_relative, speed_mps, 6.0f);

            // 1. Чекаємо, поки залишиться 100 метрів до цієї точки
            while (!isGlobalTargetReached(t_lat, t_lon, 100.0f)) {
                if (core_.hasNewDynamicTarget()) {
                    //int32_t new_lat, new_lon;
                    //float new_alt;
                    //core_.getDynamicTarget(new_lat, new_lon, new_alt);
                    //std::cout << "\033[1;33m[ROUTE_ENGINE] Отримано нову динамічну ціль! Перенаправляємося на Lat: " 
                    //          << (new_lat / 10000000.0) << " | Lon: " << (new_lon / 10000000.0) 
                    //          << " | Alt: " << new_alt << "\033[0m" << std::endl;
                    //moveToGlobalWithAccel(new_lat, new_lon, alt_relative, speed_mps, 6.0f);
                    //core_.clearDynamicTargetFlag();
                    return false; // Якщо отримали динамічну ціль, то перериваємо поточний маршрут і йдемо на нову ціль
                }
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            std::cout << "[ROUTE] Залишилося 100м до точки " << (i + 1) << ". Контролер ArduPilot починає гальмування..." << std::endl;

            // 2. Чекаємо фінального прильоту в точку (допуск 4 метри)
            while (!isGlobalTargetReached(t_lat, t_lon, 4.0f)) {
                if (core_.hasNewDynamicTarget()) {
                    //int32_t new_lat, new_lon;
                    //float new_alt;
                    //core_.getDynamicTarget(new_lat, new_lon, new_alt);
                    //std::cout << "\033[1;33m[ROUTE_ENGINE] Отримано нову динамічну ціль! Перенаправляємося на Lat: " 
                    //          << (new_lat / 10000000.0) << " | Lon: " << (new_lon / 10000000.0) 
                    //          << " | Alt: " << new_alt << "\033[0m" << std::endl;
                    //moveToGlobalWithAccel(new_lat, new_lon, alt_relative, speed_mps, 6.0f);
                    //core_.clearDynamicTargetFlag();
                    return false; // Якщо отримали динамічну ціль, то перериваємо поточний маршрут і йдемо на нову ціль
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
            std::cout << "\033[1;32m[SUCCESS] Точка " << (i + 1) << " успішно пройдена!\033[0m Фіксація 1 сек." << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }
    std::cout << "\n[ROUTE_ENGINE] Патрулювання всіх " << lap_count << " кіл маршруту повністю завершено!" << std::endl;
    return true;
    
}

bool MavlinkNavigator::isGlobalTargetReached(int32_t target_lat, int32_t target_lon, float tolerance_m) {
    int32_t c_lat = core_.getCurrentLat();
    int32_t c_lon = core_.getCurrentLon();
    // ЗАХИСТ ВІД НУЛЬОВИХ ДАНИХ: Якщо телеметрія ще не прийшла, ми точно НЕ досягли цілі
    if (c_lat == 0 || c_lon == 0) return false; // Якщо координати ще не отримані

    double lat1 = (c_lat / 10000000.0) * M_PI / 180.0;
    double lon1 = (c_lon / 10000000.0) * M_PI / 180.0;
    double lat2 = (target_lat / 10000000.0) * M_PI / 180.0;
    double lon2 = (target_lon / 10000000.0) * M_PI / 180.0;

    constexpr double R = 6371000.0; // Радіус Землі в метрах
    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;

    double x = dlon * std::cos((lat1 + lat2) / 2.0);
    double y = dlat;
    double distance_meters = std::sqrt(x * x + y * y) * R;

    std::cout << "[DEBUG_GPS] Відстань до цілі: " << distance_meters << " м" << std::endl;

    return (distance_meters <= tolerance_m);
}

bool MavlinkNavigator::flyTowardsGlobalFast(int32_t target_lat, int32_t target_lon, float alt_relative, float speed_mps) {
    core_.setLastCommandedTarget(target_lat, target_lon);
    double c_lat = (core_.getCurrentLat() / 10000000.0) * M_PI / 180.0;
    double c_lon = (core_.getCurrentLon() / 10000000.0) * M_PI / 180.0;
    double t_lat = (target_lat / 10000000.0) * M_PI / 180.0;
    double t_lon = (target_lon / 10000000.0) * M_PI / 180.0;

    // Вектор напрямку на Північ (North) та Схід (East)
    double dn = (t_lat - c_lat);
    double de = (t_lon - c_lon) * std::cos((c_lat + t_lat) / 2.0);
    double norm = std::sqrt(dn * dn + de * de);
    if (norm < 1e-9) return true;

    float vx = static_cast<float>((dn / norm) * speed_mps); // Швидкість на Північ (м/с)
    float vy = static_cast<float>((de / norm) * speed_mps); // Швидкість на Схід (м/с)

    mavlink_message_t msg;
    mavlink_msg_set_position_target_global_int_pack(
        MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
        static_cast<uint32_t>(getTimestampMs()),
        MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
        MAV_FRAME_GLOBAL_RELATIVE_ALT,
        0b0000111111000111, // Маска: керуємо швидкістю (vx, vy) + висотою (alt)
        0, 0, alt_relative,
        vx, vy, 0.0f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f
    );
    core_.sendMavlinkMessage(&msg);
    return true;
}