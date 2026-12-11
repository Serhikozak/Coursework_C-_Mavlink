#include "MavlinkCore.hpp"
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <termios.h>
#include <unistd.h>

uint64_t MavlinkCore::getTimestampMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

int MavlinkCore::openSerial(const std::string& port) {
    int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;

    struct termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_lflag = 0;
    tty.c_oflag = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        return -1;
    }

    return fd;
}

bool MavlinkCore::connect(const std::string& port) {
    link_fd = openSerial(port);
    if (link_fd < 0) {
        std::cerr << "[ERROR] Не вдалося відкрити порт: " << port << std::endl;
        return false;
    }
    tcflush(link_fd, TCIOFLUSH); // Очищаємо накопичене сміття з буфера порту!
    is_running = true;
    return true;
}

void MavlinkCore::disconnect() {
    is_running = false;
    if (io_thread.joinable()) io_thread.join();
    if (telemetry_thread.joinable()) telemetry_thread.join();
    if (link_fd >= 0) {
        close(link_fd);
        link_fd = -1;
    }
}

void MavlinkCore::sendMavlinkMessage(mavlink_message_t* msg) {
    if (link_fd < 0) return;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
    std::lock_guard<std::mutex> lock(write_mutex);
    ssize_t written = write(link_fd, buf, len);
    (void)written;
}

bool MavlinkCore::waitForAck(uint16_t cmd, uint32_t timeout_ms) {
    awaiting_cmd = cmd;
    cmd_accepted = false;
    uint64_t t0 = getTimestampMs();
    while (getTimestampMs() - t0 < timeout_ms) {
        if (cmd_accepted.load()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

void MavlinkCore::startIOLoop() {
    io_thread = std::thread([this]() {
        mavlink_message_t msg;
        mavlink_status_t status;
        uint8_t buf[256];

        while (is_running) {
            if (link_fd >= 0) {
                ssize_t n = read(link_fd, buf, sizeof(buf));
                if (n > 0) {
                    for (ssize_t i = 0; i < n; ++i) {
                        if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                            handleIncomingMessage(&msg);
                        }
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
}

void MavlinkCore::startTelemetryLoop() {
    telemetry_thread = std::thread([this]() {
        mavlink_message_t msg;

        // Початковий запит інтервалів повідомлень
        const float msg_ids[] = {33.0f, 32.0f, 193.0f, 74.0f};
        for (float id : msg_ids) {
            mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
                MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP, 511, 0,
                id, 100000.0f, 0, 0, 0, 0, 0);
            sendMavlinkMessage(&msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }

        int loop_counter = 0;
        while (is_running) {
            mavlink_msg_heartbeat_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
                MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
            sendMavlinkMessage(&msg);

            if (loop_counter % 3 == 0) {
                mavlink_msg_command_long_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
                    MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP, 511, 0,
                    87.0f, 200000.0f, 0, 0, 0, 0, 0); // ID 87 = POSITION_TARGET_GLOBAL_INT (5 Гц)
                sendMavlinkMessage(&msg);
            }

            // Повторюємо запит потоку даних для SERIAL2, доки навігація не стабілізується
            if (!ekf_healthy.load()) {
                mavlink_msg_request_data_stream_pack(MavlinkConfig::SYS_ID, MavlinkConfig::COMP_ID, &msg,
                    MavlinkConfig::TGT_SYS, MavlinkConfig::TGT_COMP,
                    MAV_DATA_STREAM_ALL, 5, 1);
                sendMavlinkMessage(&msg);
            }

            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    });
}

void MavlinkCore::handleIncomingMessage(const mavlink_message_t* m) {
    last_heartbeat[m->sysid] = getTimestampMs();

    // 1. Повідомлення від польотного контролера (SYSID == 1)
    if (m->sysid == MavlinkConfig::TGT_SYS) {
        if (m->msgid == MAVLINK_MSG_ID_HEARTBEAT && m->compid == MavlinkConfig::TGT_COMP) {
            mavlink_heartbeat_t hb;
            mavlink_msg_heartbeat_decode(m, &hb);
            current_mode = hb.custom_mode;
            bool armed_now = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            if (armed_now && !is_armed.load()) {
                std::cout << "[TELEMETRY] Отримано підтвердження ARMED від автопілота!" << std::endl;
            }
            is_armed = armed_now;
        }
        else if (m->msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
            mavlink_command_ack_t ack;
            mavlink_msg_command_ack_decode(m, &ack);
            if (ack.command == awaiting_cmd.load() && ack.result == MAV_RESULT_ACCEPTED) {
                cmd_accepted = true;
            }
        }
        else if (m->msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
            mavlink_global_position_int_t pos;
            mavlink_msg_global_position_int_decode(m, &pos);
            current_lat = pos.lat;
            current_lon = pos.lon;
            current_alt = pos.relative_alt / 1000.0f;
            float vx = pos.vx / 100.0f;
            float vy = pos.vy / 100.0f;
            current_ground_speed = std::sqrt(vx * vx + vy * vy);

            // Резервна фіксація готовності, якщо GPS вже віддає реальні координати
            //if (pos.lat != 0 && pos.lon != 0) {
            //    ekf_healthy = true;
            //}
        }
        else if (m->msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
            mavlink_local_position_ned_t ned;
            mavlink_msg_local_position_ned_decode(m, &ned);
            local_pos_x = ned.x;
            local_pos_y = ned.y;
        }
        else if (m->msgid == MAVLINK_MSG_ID_VFR_HUD) {
            mavlink_vfr_hud_t hud;
            mavlink_msg_vfr_hud_decode(m, &hud);
            current_ground_speed = hud.groundspeed;
        }
        else if (m->msgid == MAVLINK_MSG_ID_GPS_RAW_INT) {
            mavlink_gps_raw_int_t gps;
            mavlink_msg_gps_raw_int_decode(m, &gps);
            // fix_type >= 3 означає повноцінний 3D GPS Fix (EKF3 готовий до роботи)
            if (gps.fix_type >= 3 && gps.satellites_visible >= 10 && gps.eph < 150) {
                ekf_healthy = true;
            }
        }
        else if (m->msgid == MAVLINK_MSG_ID_STATUSTEXT) {
            mavlink_statustext_t st;
            mavlink_msg_statustext_decode(m, &st);

            char text[51]{};
            std::memcpy(text, st.text, sizeof(st.text));
            std::string msg_str(text);

            if (msg_str.find("is using GPS") != std::string::npos) {
                ekf_healthy = true;
                std::cout << "[TELEMETRY] Автопілот підтвердив: " << msg_str << std::endl;
            }
        }
        else if (m->msgid == MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT) { // ID = 87 (звіт автопілота)
            mavlink_position_target_global_int_t pt;
            mavlink_msg_position_target_global_int_decode(m, &pt);

            if (pt.lat_int != 0 && pt.lon_int != 0) {
                bool is_our_cmd = (std::abs(pt.lat_int - last_cmd_lat.load()) < 1500 &&
                                   std::abs(pt.lon_int - last_cmd_lon.load()) < 1500);
                bool is_prev_cmd = (std::abs(pt.lat_int - prev_cmd_lat.load()) < 1500 &&
                                    std::abs(pt.lon_int - prev_cmd_lon.load()) < 1500);
                
                bool is_new_target = (std::abs(pt.lat_int - dynamic_target_lat.load()) > 1500 ||
                                      std::abs(pt.lon_int - dynamic_target_lon.load()) > 1500);

                if (!is_our_cmd && !is_prev_cmd && is_new_target) {
                    dynamic_target_lat = pt.lat_int;
                    dynamic_target_lon = pt.lon_int;
                    dynamic_target_alt = pt.alt;
                    new_target_available = true;
                    std::cout << "\n\033[1;36m[AUTOPILOT_TARGET] Автопілот прийняв нову ціль: Lat="
                              << (pt.lat_int / 10000000.0) << " Lon=" << (pt.lon_int / 10000000.0) << "\033[0m" << std::endl;
                }
            }
        }
    }

    // 2. Перехоплення кліку "Go here" від QGroundControl (SYSID == 255)
    else if (m->sysid == 255 && m->msgid == MAVLINK_MSG_ID_MISSION_ITEM_INT) {
        mavlink_mission_item_int_t item;
        mavlink_msg_mission_item_int_decode(m, &item);
        if (item.x != 0 && item.y != 0) {
            int32_t d_lat = std::abs(item.x - dynamic_target_lat.load());
            int32_t d_lon = std::abs(item.y - dynamic_target_lon.load());
            if (d_lat > 1500 || d_lon > 1500) {
                dynamic_target_lat = item.x;
                dynamic_target_lon = item.y;
                dynamic_target_alt = item.z;
                new_target_available = true;
                std::cout << "\n\033[1;36m[QGC_INTERCEPT] Перехоплено точку Go Here: Lat="
                          << (item.x / 10000000.0) << " Lon=" << (item.y / 10000000.0) << "\033[0m" << std::endl;
            }
        }
    }
    else if (m->sysid == 255 && m->msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT) {
        mavlink_set_position_target_global_int_t target;
        mavlink_msg_set_position_target_global_int_decode(m, &target);
        if (target.lat_int != 0 && target.lon_int != 0) {
            int32_t d_lat = std::abs(target.lat_int - dynamic_target_lat.load());
            int32_t d_lon = std::abs(target.lon_int - dynamic_target_lon.load());
            if (d_lat > 1500 || d_lon > 1500) {
                dynamic_target_lat = target.lat_int;
                dynamic_target_lon = target.lon_int;
                dynamic_target_alt = target.alt;
                new_target_available = true;
                std::cout << "\n\033[1;36m[QGC_INTERCEPT] Перехоплено ціль SetPosition: Lat="
                          << (target.lat_int / 10000000.0) << " Lon=" << (target.lon_int / 10000000.0) << "\033[0m" << std::endl;
            }
        }
    }
}