// Software-only HIL_SENSOR fixtures and a passive decoder. Never emits vehicle commands.
#include <common/mavlink.h>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <random>

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    const bool turns = std::strcmp(argv[1], "turns") == 0;
    if (std::strcmp(argv[1], "imu") == 0 || turns) {
        std::mt19937 generator(291224);
        std::normal_distribution<float> noise;
        for (unsigned i = 1; i <= (turns ? 15000U : 6500U); ++i) {
            mavlink_hil_sensor_t imu{};
            imu.time_usec = 4000ULL * i;
            imu.zacc = -9.80665f;
            imu.xmag = 0.22f;
            imu.zmag = 0.42f;
            imu.abs_pressure = 1013.25f;
            if (turns) {
                // Independent reference vector in gauss from AirSim EarthUtils.hpp
                // (Seattle example). Do not synthesize this from the EKF parameter.
                constexpr double north = .250394, east = .0340771;
                const double t = i * .004;
                double yaw = 0., rate = 0.;
                for (int n = 0; n < 4; ++n) {
                    const double u = (t - 23. - 8.*n)/3.;
                    if (u >= 1.) yaw += M_PI_2;
                    else if (u > 0.) {
                        yaw += M_PI_2 * u*u*(3.-2.*u);
                        rate = M_PI * u*(1.-u);
                    }
                }
                // Fixed-seed perturbations exercise normal sensor validation.
                // Identical barometer/magnetometer samples would flag stale data.
                imu.zgyro = rate + .0002f*noise(generator);
                imu.xmag = north*std::cos(yaw) + east*std::sin(yaw) + .002f*noise(generator);
                imu.ymag = east*std::cos(yaw) - north*std::sin(yaw) + .002f*noise(generator);
                imu.zmag = .36567f + .002f*noise(generator);
                imu.abs_pressure += .003f*noise(generator);
            }
            imu.temperature = 20.f;
            imu.fields_updated = 0x1fff;
            mavlink_message_t msg{};
            mavlink_msg_hil_sensor_encode(42, MAV_COMP_ID_IMU, &msg, &imu);
            uint8_t buf[MAVLINK_MAX_PACKET_LEN];
            auto size = mavlink_msg_to_send_buffer(buf, &msg);
            if (std::fwrite(buf, 1, size, stdout) != size) return 3;
            if (i % 25 == 0) {
                mavlink_hil_gps_t gps{};
                gps.time_usec = imu.time_usec;
                gps.fix_type = 3;
                gps.lat = turns ? 476414680 : 470000000;
                gps.lon = turns ? -1221401650 : 80000000;
                gps.satellites_visible = 12;
                gps.eph = 60;
                gps.epv = 80;
                mavlink_msg_hil_gps_encode(42, MAV_COMP_ID_GPS, &msg, &gps);
                size = mavlink_msg_to_send_buffer(buf, &msg);
                if (std::fwrite(buf, 1, size, stdout) != size) return 3;
            }
        }
        return 0;
    }
    if (std::strcmp(argv[1], "decode")) return 2;
    mavlink_message_t msg{};
    mavlink_status_t status{};
    int ch;
    while ((ch = std::getchar()) != EOF) {
        if (!mavlink_parse_char(MAVLINK_COMM_0, ch, &msg, &status)) continue;
        int armed = -1;
        if (msg.msgid == MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS)
            armed = !!(mavlink_msg_hil_actuator_controls_get_mode(&msg) & MAV_MODE_FLAG_SAFETY_ARMED);
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT)
            armed = !!(mavlink_msg_heartbeat_get_base_mode(&msg) & MAV_MODE_FLAG_SAFETY_ARMED);
        std::printf("%u %d\n", unsigned(msg.msgid), armed);
        if (armed > 0) return 4;
    }
    return 0;
}
