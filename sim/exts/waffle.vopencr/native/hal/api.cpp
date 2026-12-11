// Power and wiring of the virtual board: a USB pseudo-terminal for the SBC, the firmware thread running the
// unmodified setup()/loop() of turtlebot3_manipulation.ino, and the C API the simulator uses as the physical world.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <pty.h>
#include <termios.h>

#include "sim.h"

void setup();  // turtlebot3_manipulation.ino
void loop();

namespace {
int master_fd = -1, slave_fd = -1;
std::string link_path;
std::thread fw;
std::atomic<bool> running{false};
std::atomic<bool> booted{false};  // setup() returned: the board answers on the port
// ponytail: the real loop() runs as fast as the STM32 allows; the host loop sleeps this long between passes
// (measure the board's request -> response time and set VOPENCR_LOOP_US to match).
const int loop_us = getenv("VOPENCR_LOOP_US") ? atoi(getenv("VOPENCR_LOOP_US")) : 200;
constexpr double WHEEL_RADIUS = 0.033, WHEEL_SEPARATION = 0.287;  // kinematic stand-in only

void kinematic_imu() {  // no simulator: IMU from the wheel speeds of a flat, slip-free base
  sim::imu.gyro[0] = sim::imu.gyro[1] = 0;
  sim::imu.gyro[2] = WHEEL_RADIUS * (sim::servos[1].present_vel - sim::servos[0].present_vel) / WHEEL_SEPARATION;
  sim::imu.acc[0] = sim::imu.acc[1] = 0;
  sim::imu.acc[2] = 9.80665;
}
}  // namespace

namespace sim {
int pty_master() { return master_fd; }
void log_line(const char *s) {
  fprintf(stderr, "[opencr fw] %s\n", s);
  fflush(stderr);
}
}  // namespace sim

#define VO_API __attribute__((visibility("default")))
extern "C" {

// Power on: start the firmware. start_joints = joint1-4, gripper servo angle [rad]. kinematic = 1 without a simulator.
VO_API int vo_start(const char *port, const double *start_joints, int kinematic) {
  if (running) return -1;
  if (openpty(&master_fd, &slave_fd, nullptr, nullptr, nullptr) != 0) return -2;
  termios t;
  tcgetattr(slave_fd, &t);
  cfmakeraw(&t);  // raw bytes, no echo: like a USB CDC port
  tcsetattr(slave_fd, TCSANOW, &t);
  fcntl(master_fd, F_SETFL, fcntl(master_fd, F_GETFL) | O_NONBLOCK);
  link_path = port;
  unlink(port);
  if (symlink(ttyname(slave_fd), port) != 0) return -3;
  sim::kinematic = kinematic != 0;
  sim::servos_init(start_joints);
  running = true;
  fw = std::thread([] {
    setup();
    booted = true;
    // setup() returned: the board answers on the port from now on, so the SBC-side bringup can start
    fprintf(stderr, "[vopencr] \033[1;32mSIM READY\033[0m: firmware booted on %s, start the bringup now\n",
            link_path.c_str());
    fflush(stderr);
    int64_t last = sim::clock_us();
    while (running) {
      const int64_t now = sim::clock_us();
      sim::servos_step((now - last) * 1e-6);
      last = now;
      if (sim::kinematic) {
        std::lock_guard<std::mutex> lock(sim::mutex);
        kinematic_imu();
      }
      loop();
      std::this_thread::sleep_for(std::chrono::microseconds(loop_us));
    }
  });
  fprintf(stderr, "[vopencr] power on: %s -> %s\n", port, ttyname(slave_fd));
  return 0;
}

// Power off. The firmware's static state only resets with a new process (like a real board needs a power cycle).
VO_API void vo_stop(void) {
  if (!running) return;
  running = false;
  if (fw.joinable()) fw.join();
  unlink(link_path.c_str());
  close(master_fd);
  close(slave_fd);
}

// Servo setpoints for the plant: wheel L/R velocity [rad/s], joint1-4 + gripper servo angle [rad], torque on (7)
VO_API void vo_get_targets(double *wheel_vel, double *joint_pos, int *torque) {
  std::lock_guard<std::mutex> lock(sim::mutex);
  for (int i = 0; i < 2; ++i) wheel_vel[i] = sim::servos[i].setpoint_vel;
  for (int i = 0; i < 5; ++i) joint_pos[i] = sim::servos[2 + i].setpoint_pos;
  for (int i = 0; i < 7; ++i) torque[i] = sim::servos[i].table[64];
}

// What the plant measured: wheel / joint positions and velocities (servo angles), joint currents [A], IMU in imu_link
VO_API void vo_set_state(const double *wheel_pos, const double *wheel_vel, const double *joint_pos, const double *joint_vel,
                  const double *current, const double *gyro, const double *acc) {
  std::lock_guard<std::mutex> lock(sim::mutex);
  sim::kinematic = false;
  for (int i = 0; i < 2; ++i) {
    sim::servos[i].present_pos = wheel_pos[i];
    sim::servos[i].present_vel = wheel_vel[i];
  }
  for (int i = 0; i < 5; ++i) {
    sim::servos[2 + i].present_pos = joint_pos[i];
    sim::servos[2 + i].present_vel = joint_vel[i];
    sim::servos[2 + i].present_current = current ? current[i] : 0.0;
  }
  for (int i = 0; i < 3; ++i) {
    sim::imu.gyro[i] = gyro[i];
    sim::imu.acc[i] = acc[i];
  }
}

// 1 once the firmware has booted (setup() returned, "SIM READY"): the SBC-side bringup can start
VO_API int vo_ready(void) { return booted ? 1 : 0; }

// Physics time [s] of the state just set: from here on the board's clock (millis, the servo profiles) follows it.
VO_API void vo_set_time(double t) { sim::set_clock_us((int64_t)std::llround(t * 1e6)); }

// The plant was reset under the board (simulator Stop -> Play): the profiles restart from where the joints now are,
// toward the goals the SBC last wrote, as a real servo does when the arm is moved by hand. Resetting the goals too
// would leave ros2_control's commands (only changes are sent) and the board apart until the next command.
VO_API void vo_resync(void) {
  std::lock_guard<std::mutex> lock(sim::mutex);
  for (auto &s : sim::servos) {
    s.setpoint_pos = s.present_pos;
    s.setpoint_vel = 0;
  }
}

}  // extern "C"
