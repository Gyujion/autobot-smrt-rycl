// State shared between the HAL (firmware thread) and the C API (simulator thread).
#pragma once
#include <stdint.h>
#include <mutex>

namespace sim {

constexpr int N_SERVOS = 7;  // bus order: wheel L (ID 1), wheel R (ID 2), joint1-4 (ID 11-14), gripper (ID 15)

struct Servo {
  uint8_t id;
  uint16_t model;     // XM430-W210 = 1030 (wheels), XM430-W350 = 1020 (arm)
  uint8_t mode;       // Operating Mode: 1 velocity, 3 position, 5 current-based position
  uint8_t table[147];  // XM430 control table (RAM + EEPROM image)
  // servo-internal motion (profile generator) and what the plant reports
  double setpoint_pos = 0, setpoint_vel = 0;  // [rad], [rad/s] sent to the plant
  double present_pos = 0, present_vel = 0, present_current = 0;  // [rad], [rad/s], [A]
};

struct Imu {
  double gyro[3] = {0, 0, 0};             // [rad/s] chip axes = imu_link
  double acc[3] = {0, 0, 9.80665};        // [m/s^2] specific force
};

extern std::mutex mutex;  // guards servos and imu
extern Servo servos[N_SERVOS];
extern Imu imu;
extern bool kinematic;  // no simulator attached: present follows the setpoint

// Board clock [us]. A simulator drives it with the physics time (vo_set_time), so the firmware and the servo
// profiles run on sim time however fast the simulator goes; without one it is the steady clock.
int64_t clock_us();
void set_clock_us(int64_t us);
int pty_master();
void bus_write(const uint8_t *buf, size_t len);  // master -> servos
int bus_available();
int bus_read();
void servos_init(const double start[5]);
void servos_step(double dt);  // profile generators (servo firmware), called from the firmware thread
void log_line(const char *s);

}  // namespace sim
