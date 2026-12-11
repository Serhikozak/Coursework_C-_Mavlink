#pragma once
#include "interfaces/IMavlinkConnection.hpp"
#include "interfaces/IMavlinkTelemetry.hpp"
#include "interfaces/IMavlinkFlight.hpp"
#include "MavlinkConfig.hpp"
#include <mavlink/common/mavlink.h>
#include <atomic>
#include <thread>
#include <mutex>
#include <map>
#include <cstdint>
#include <vector>

class MavlinkCore : public IMavlinkConnection,
                           public IMavlinkTelemetry {
private:
    // З'єднання та багатопотоковість
    int link_fd{-1};
    std::atomic<bool> is_running{false};
    std::thread io_thread;
    std::thread telemetry_thread;
    std::mutex write_mutex;

    // Стан транспортного засобу
    std::atomic<uint32_t> current_mode{0};
    std::atomic<bool> cmd_accepted{false};
    std::atomic<uint16_t> awaiting_cmd{0};
    std::atomic<bool> rc_override_active{false};
    std::map<uint8_t, uint64_t> last_heartbeat;

     // Телеметрія та навігаційні дані
    std::atomic<float> current_alt{0.0f};
    std::atomic<float> local_pos_x{0.0f}; // Позиція North (X)
    std::atomic<float> local_pos_y{0.0f}; // Позиція East (Y)
    std::atomic<float> current_roll{0.0f};
    std::atomic<float> current_pitch{0.0f};
    std::atomic<float> current_yaw{0.0f};
    std::atomic<int32_t> current_lat{0};
    std::atomic<int32_t> current_lon{0};
    std::atomic<float> current_ground_speed{0.0f};
    std::atomic<bool> ekf_healthy{false};

    // Динамічна ціль із GCS
    std::atomic<int32_t> dynamic_target_lat{0};
    std::atomic<int32_t> dynamic_target_lon{0};
    std::atomic<float> dynamic_target_alt{0.0f};
    std::atomic<bool> new_target_available{false};
    std::atomic<int32_t> last_cmd_lat{0};
    std::atomic<int32_t> last_cmd_lon{0};
    std::atomic<int32_t> prev_cmd_lat{0};
    std::atomic<int32_t> prev_cmd_lon{0};

    std::atomic<bool> is_armed{false};
    
    

    // Внутрішні хелпери
    int openSerial(const std::string& port);
    //void sendMavlinkMessage(mavlink_message_t* msg);
    void handleIncomingMessage(const mavlink_message_t* msg);
    //bool waitForAck(uint16_t cmd, uint32_t timeout_ms = 2000);
    uint64_t getTimestampMs();

public:
    MavlinkCore() = default;
    ~MavlinkCore() override { disconnect(); }

    // 1. З'єднання та фонові потоки (IMavlinkConnection)
    bool connect(const std::string& port) override;
    void disconnect() override;
    void startIOLoop() override;
    void startTelemetryLoop() override;

    // 4. Телеметрія та динамічна ціль (IMavlinkTelemetry)
    float getCurrentAltitude() const override { return current_alt.load(); }
    float getCurrentGroundSpeed() const override { return current_ground_speed.load(); }
    int32_t getCurrentLat() const override { return current_lat.load(); }
    int32_t getCurrentLon() const override { return current_lon.load(); }
    bool isEkfHealthy() const override { return ekf_healthy.load(); }
    
    bool hasNewDynamicTarget()  const override {return new_target_available.load(); } // Поки що не реалізовано
    void getDynamicTarget(int32_t& out_lat, int32_t& out_lon, float& out_alt) const override {
        out_lat = dynamic_target_lat.load();
        out_lon = dynamic_target_lon.load();
        out_alt = dynamic_target_alt.load();
    }
    void clearDynamicTargetFlag() override { new_target_available = false; }
    void setLastCommandedTarget(int32_t lat, int32_t lon) {
        prev_cmd_lat = last_cmd_lat.load();
        prev_cmd_lon = last_cmd_lon.load();
        last_cmd_lat = lat;
        last_cmd_lon = lon;
    }

    // 3. Публічний низькорівневий доступ для MavlinkNavigator
    void sendMavlinkMessage(mavlink_message_t* msg);
    bool waitForAck(uint16_t cmd, uint32_t timeout_ms = 2000);
    uint32_t getCurrentMode() const { return current_mode.load(); }
    float getLocalPosX() const { return local_pos_x.load(); }
    float getLocalPosY() const { return local_pos_y.load(); }

    bool isArmed() const { return is_armed.load(); }

    // 2. Базове керування та параметри (IMavlinkControl)
    //bool setMode(uint32_t mode) override;
    //bool armMotors() override;
    //bool takeoff(float altitude) override;
    //bool setParameter(const char* param_id, float value) override;

    // 3. Навігація: локальна та GPS (IMavlinkNavigation)
    //bool moveToLocalOffset(float north, float east, float down) override;
    //bool isTargetReached(float target_n, float target_e, float tolerance = 1.5f) override;

    //bool moveToGlobalWithAccel(int32_t lat, int32_t lon, float alt_relative, float max_speed, float accel) override;
    //bool flyTowardsGlobalFast(int32_t target_lat, int32_t target_lon, float alt_relative, float speed_mps) override;
    //bool patrolRoute(const std::vector<MavlinkConfig::GPS_Point>& route, float alt_relative, float speed_mps, int lap_count) override;
    //bool isGlobalTargetReached(int32_t target_lat, int32_t target_lon, float tolerance_m = 3.0f) override;
};