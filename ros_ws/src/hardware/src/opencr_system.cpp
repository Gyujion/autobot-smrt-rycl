// ros2_control system for the OpenCR board running the turtlebot3_manipulation firmware. The board is one DYNAMIXEL
// device (ID 200) whose control table carries the wheels, the arm and gripper servos and the IMU: one read of the
// whole table per cycle, then the wheel and joint goals. The same code drives the real board (/dev/ttyACM0) and the
// virtual one (sim/exts/waffle.vopencr on /tmp/vopencr).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "dynamixel_sdk/dynamixel_sdk.h"
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace waffle_hardware
{
namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

// Control table of the firmware (firmware/vendor/turtlebot3_ros2; the virtual board's
// tests/test_contract.py checks the same addresses).
constexpr uint8_t ID = 200;
constexpr int BAUD = 1000000;
constexpr uint16_t TABLE_SIZE = 344;
constexpr uint16_t CONNECT_MANIPULATOR = 16, HEARTBEAT = 19, IMU_RECALIBRATION = 59;
constexpr uint16_t IMU_GYRO = 60, IMU_ACC = 72, IMU_QUAT = 96;  // float: x y z; quaternion w x y z
constexpr uint16_t WHEEL_CURRENT = 120, WHEEL_VELOCITY = 128, WHEEL_POSITION = 136;  // int32: left, right
constexpr uint16_t CONNECT_WHEELS = 148, TORQUE_WHEELS = 149, CMD_VEL = 150;  // int32 x6: linear xyz, angular xyz
constexpr uint16_t TORQUE_JOINTS = 199, GOAL_POSITION = 200;  // int32 x5: joint1-4, gripper
constexpr uint16_t GOAL_POSITION_WRITE_JOINTS = 220, GOAL_POSITION_WRITE_GRIPPER = 221;
static_assert(GOAL_POSITION_WRITE_JOINTS == GOAL_POSITION + 20 && GOAL_POSITION_WRITE_GRIPPER == GOAL_POSITION + 21,
  "write() sends the goals and both write flags as one block");
constexpr uint16_t PRESENT_POSITION = 224, PRESENT_VELOCITY = 244;  // int32 x5
constexpr uint16_t PRESENT_CURRENT = 264;  // int16 x5
constexpr uint16_t PROFILE_ACCELERATION = 284, PROFILE_ACCELERATION_WRITE = 304;  // write flags: joints, gripper
constexpr uint16_t PROFILE_VELOCITY = 308, PROFILE_VELOCITY_WRITE = 328;
constexpr uint16_t GOAL_CURRENT_GRIPPER = 340, GOAL_CURRENT_WRITE_GRIPPER = 343;

// XL430/XM430 units (emanual.robotis.com, X series control table) and the firmware's own constants.
constexpr double TICK_TO_RAD = 2.0 * M_PI / 4096.0;
constexpr double ZERO_TICK = 2048.0;  // arm servos: 0 rad at the middle of 0..4096
constexpr double VELOCITY_UNIT = 0.229 * 2.0 * M_PI / 60.0;  // 0.229 rpm -> rad/s
constexpr double CURRENT_UNIT = 0.00269;  // 2.69 mA -> A
// gripper servo angle -> finger travel (one finger) and the finger position at servo angle 0: caliper gaps between
// the pads (measure/, 2026-11-30) are the URDF's (2 (joint + 9.8 mm)) less 6.6 mm from 0.010 to 0.025 m
constexpr double GRIPPER_M_PER_RAD = -0.015, GRIPPER_ZERO_M = -0.0033;
constexpr int16_t GRIPPER_GOAL_CURRENT = 80;
constexpr double WHEEL_RADIUS = 0.033, WHEEL_SEPARATION = 0.287;  // the firmware's Waffle Pi values
// Wheel speed cap, m/s at the firmware's radius: the servo's 330 units / the firmware's 1263.63 units per m/s, less the
// twist's rounding (0.5 cm/s + 0.5 crad/s x 0.1435 m)
constexpr double WHEEL_MAX_MPS = 330 / 1263.632956882 - 0.0058;
// Failed cycles in a row before the hardware reports ERROR (200 ms at the 50 Hz update rate). An ERROR makes the
// controller manager deactivate the hardware and stop every controller, so one lost USB packet must not end the run.
// The firmware stops the wheels by itself after 500 ms without a heartbeat.
constexpr int MAX_MISSES = 10;

const std::array<const char *, 4> ARM = {"joint1", "joint2", "joint3", "joint4"};
const rclcpp::Logger LOG = rclcpp::get_logger("waffle_hardware");

// Gravity torque on joint2 and joint3 (N m, + pulls the joint toward +, i.e. the arm down in front). Their axes are
// horizontal, so the arm is planar in its own vertical plane whatever joint1 is: x forward along the arm, z up, a
// joint angle a turns (x, z) to (x cos a + z sin a, -x sin a + z cos a). Masses and centres of mass from
// model/waffle.urdf (2026-12-04); link5 carries the fingers, the wrist bracket and the D435 (0.3044 kg together).
constexpr double G = 9.81;
constexpr double M3 = 0.1116, C3X = 0.00958, C3Z = 0.11128;  // link3 in its frame (joint2)
constexpr double L3X = 0.024, L3Z = 0.128;  // joint3 in the link3 frame
constexpr double M4 = 0.1043, C4X = 0.09924, C4Z = 0.0;  // link4 in its frame (joint3)
constexpr double L4X = 0.124, L4Z = 0.0;  // joint4 in the link4 frame
constexpr double M5 = 0.3044, C5X = 0.03937, C5Z = 0.02306;  // link5 and what it carries, in its frame (joint4)

std::array<double, 2> gravity_torque(double q2, double q3, double q4)
{
  const auto x = [](double px, double pz, double a) {return px * std::cos(a) + pz * std::sin(a);};
  const double a3 = q2 + q3, a4 = a3 + q4;
  const double j4x = x(L3X, L3Z, q2) + x(L4X, L4Z, a3);  // joint4 forward of joint2
  const double x3 = x(C3X, C3Z, q2);
  const double x4 = x(L3X, L3Z, q2) + x(C4X, C4Z, a3);
  const double x5 = j4x + x(C5X, C5Z, a4);
  const double j3x = x(L3X, L3Z, q2);
  return {G * (M3 * x3 + M4 * x4 + M5 * x5), G * (M4 * (x4 - j3x) + M5 * (x5 - j3x))};
}
}  // namespace

class OpenCRSystem : public hardware_interface::SystemInterface
{
public:
  ~OpenCRSystem() override
  {
    if (port_) {
      port_->closePort();
    }
  }

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    auto & p = info_.hardware_parameters;
    for (const char * key : {"joints_profile_acceleration", "joints_profile_velocity",
        "gripper_profile_acceleration", "gripper_profile_velocity"})
    {
      if (!p.count(key)) {
        RCLCPP_FATAL(LOG, "missing hardware parameter %s", key);
        return CallbackReturn::ERROR;
      }
    }
    profile_ = {std::stoi(p["joints_profile_acceleration"]), std::stoi(p["joints_profile_velocity"]),
      std::stoi(p["gripper_profile_acceleration"]), std::stoi(p["gripper_profile_velocity"])};
    if (p.count("arm_sag_rad_per_nm")) {
      std::istringstream(p["arm_sag_rad_per_nm"]) >> sag_[0] >> sag_[1];
    }
    RCLCPP_INFO(LOG, "arm sag compensation: joint2 %.4f, joint3 %.4f rad per N m", sag_[0], sag_[1]);
    if (p.count("imu_calibration_wait_s")) {
      imu_calibration_wait_s_ = std::stod(p["imu_calibration_wait_s"]);
    }
    port_.reset(dynamixel::PortHandler::getPortHandler(p["port"].c_str()));
    packet_ = dynamixel::PacketHandler::getPacketHandler(2.0);
    if (!port_->openPort() || !port_->setBaudRate(BAUD)) {
      RCLCPP_FATAL(LOG, "cannot open %s", p["port"].c_str());
      return CallbackReturn::ERROR;
    }
    if (!read_table_patiently()) {
      RCLCPP_FATAL(LOG, "no OpenCR (ID %d) on %s", ID, p["port"].c_str());
      return CallbackReturn::ERROR;
    }
    if (!get<uint8_t>(CONNECT_MANIPULATOR) || !get<uint8_t>(CONNECT_WHEELS)) {
      RCLCPP_FATAL(LOG, "OpenCR reports manipulator %d, wheels %d (1 = connected)",
        get<uint8_t>(CONNECT_MANIPULATOR), get<uint8_t>(CONNECT_WHEELS));
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    heartbeat();
    // The firmware calibrates before it answers: send without waiting for the status packet.
    packet_->write1ByteTxOnly(port_.get(), ID, IMU_RECALIBRATION, 1);
    RCLCPP_INFO(LOG, "IMU re-calibration (%.1f s wait, keep the robot still)", imu_calibration_wait_s_);
    std::this_thread::sleep_for(std::chrono::duration<double>(imu_calibration_wait_s_));
    if (!read_table_patiently()) {
      return CallbackReturn::ERROR;
    }
    // Hold the present pose: the controllers start from it.
    const auto arm = arm_state();
    for (size_t i = 0; i < ARM.size(); ++i) {
      set_command(std::string(ARM[i]) + "/position", arm[i]);
    }
    set_command("gripper_left_joint/position", present_gripper());
    set_command("wheel_left_joint/velocity", 0.0);
    set_command("wheel_right_joint/velocity", 0.0);
    sent_ = false;
    if (write(rclcpp::Time(), rclcpp::Duration(0, 0)) != return_type::OK ||
      !write<uint8_t>(TORQUE_JOINTS, 1) || !write<uint8_t>(TORQUE_WHEELS, 1))
    {
      stop_wheels();
      return CallbackReturn::ERROR;
    }
    active_ = true;
    read_misses_ = write_misses_ = 0;
    heartbeat();
    arm_profile_ = {profile_[0], profile_[1]};
    write_five(PROFILE_ACCELERATION, profile_[0], profile_[2]);
    write<uint8_t>(PROFILE_ACCELERATION_WRITE, 1);
    write<uint8_t>(PROFILE_ACCELERATION_WRITE + 1, 1);
    write_five(PROFILE_VELOCITY, profile_[1], profile_[3]);
    write<uint8_t>(PROFILE_VELOCITY_WRITE, 1);
    write<uint8_t>(PROFILE_VELOCITY_WRITE + 1, 1);
    write<int16_t>(GOAL_CURRENT_GRIPPER, GRIPPER_GOAL_CURRENT);
    write<uint8_t>(GOAL_CURRENT_WRITE_GRIPPER, 1);
    RCLCPP_INFO(LOG, "torque on");
    return CallbackReturn::SUCCESS;
  }

  // Stopping the stack (or an ERROR) only stops the wheels: the servos keep their torque and hold the last goal, so
  // the arm does not drop. The firmware also stops the wheels by itself 500 ms after the last heartbeat. The torque
  // goes off with the 12 V switch.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    if (active_) {
      stop_wheels();
      active_ = false;
      RCLCPP_INFO(LOG, "wheels stopped, arm holds its pose");
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override {return on_deactivate(state);}

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!read_table()) {
      return tolerate(read_misses_, "OpenCR feedback lost");  // the states keep the last good table
    }
    read_misses_ = 0;
    const std::array<const char *, 2> wheels = {"wheel_left_joint", "wheel_right_joint"};
    for (size_t i = 0; i < wheels.size(); ++i) {
      const std::string w = wheels[i];
      set_state(w + "/position", get<int32_t>(WHEEL_POSITION + 4 * i) * TICK_TO_RAD);  // cumulative ticks
      set_state(w + "/velocity", get<int32_t>(WHEEL_VELOCITY + 4 * i) * VELOCITY_UNIT);
      set_state(w + "/effort", get<int32_t>(WHEEL_CURRENT + 4 * i) * CURRENT_UNIT);  // A, not N m
    }
    const auto arm = arm_state();
    for (size_t i = 0; i < ARM.size(); ++i) {
      const std::string j = ARM[i];
      set_state(j + "/position", arm[i]);
      set_state(j + "/velocity", get<int32_t>(PRESENT_VELOCITY + 4 * i) * VELOCITY_UNIT);
      set_state(j + "/effort", get<int16_t>(PRESENT_CURRENT + 2 * i) * CURRENT_UNIT);
    }
    const double gripper_velocity = get<int32_t>(PRESENT_VELOCITY + 16) * VELOCITY_UNIT * GRIPPER_M_PER_RAD;
    const double gripper_current = get<int16_t>(PRESENT_CURRENT + 8) * CURRENT_UNIT;
    for (const char * g : {"gripper_left_joint", "gripper_right_joint"}) {
      set_state(std::string(g) + "/position", present_gripper());
      set_state(std::string(g) + "/velocity", gripper_velocity);
      set_state(std::string(g) + "/effort", gripper_current);
    }
    const std::array<const char *, 3> xyz = {"x", "y", "z"};
    for (size_t i = 0; i < 3; ++i) {
      set_state(std::string("imu/angular_velocity.") + xyz[i], static_cast<double>(get<float>(IMU_GYRO + 4 * i)));
      set_state(std::string("imu/linear_acceleration.") + xyz[i], static_cast<double>(get<float>(IMU_ACC + 4 * i)));
      set_state(std::string("imu/orientation.") + xyz[i], static_cast<double>(get<float>(IMU_QUAT + 4 + 4 * i)));
    }
    set_state("imu/orientation.w", static_cast<double>(get<float>(IMU_QUAT)));
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    heartbeat();
    // The firmware takes a body twist (cm/s, crad/s) and does the wheel kinematics itself.
    double left = get_command("wheel_left_joint/velocity") * WHEEL_RADIUS;
    double right = get_command("wheel_right_joint/velocity") * WHEEL_RADIUS;
    // A wheel goal over the XM430-W210's Velocity Limit (330 x 0.229 rpm) is refused by the servo, which then stops:
    // the firmware clamps at 337 only. Both wheels scale down together (same path curvature) to stay under it
    // (lifted wheels, 2026-11-30: 1.78 rad/s turned, 1.80 rad/s stood still).
    const double fastest = std::max(std::abs(left), std::abs(right));
    if (fastest > WHEEL_MAX_MPS) {
      left *= WHEEL_MAX_MPS / fastest;
      right *= WHEEL_MAX_MPS / fastest;
    }
    std::array<int32_t, 6> twist{};
    twist[0] = static_cast<int32_t>(std::lround((left + right) / 2.0 * 100));  // rounded: truncation lost ~0.5 cm/s
    twist[5] = static_cast<int32_t>(std::lround((right - left) / WHEEL_SEPARATION * 100));
    std::array<double, 4> arm{};
    for (size_t i = 0; i < ARM.size(); ++i) {
      arm[i] = get_command(std::string(ARM[i]) + "/position");
    }
    // The servo goal sits above the commanded pose by the sag gravity will add there
    const auto sag = arm_sag(arm);
    std::array<int32_t, 5> goal{};
    for (size_t i = 0; i < ARM.size(); ++i) {
      goal[i] = to_tick(arm[i] - sag[i]);
    }
    goal[4] = to_tick((get_command("gripper_left_joint/position") - GRIPPER_ZERO_M) / GRIPPER_M_PER_RAD);
    // Only changes go to the board: every goal write makes the firmware write the servos (a sync write for the
    // joints, a single write for the gripper) inside its loop, and a resting robot needs none. The goals and their
    // two write flags are one write; a flag of 0 leaves that part alone. The heartbeat still goes every cycle.
    std::array<uint8_t, 22> block{};
    std::memcpy(block.data(), goal.data(), sizeof(goal));
    block[20] = !sent_ || !std::equal(goal.begin(), goal.end() - 1, sent_goal_.begin());  // 220: joints
    block[21] = !sent_ || goal[4] != sent_goal_[4];  // 221: gripper
    bool ok = true;
    if (!sent_ || twist != sent_twist_) {
      ok = write_bytes(CMD_VEL, twist.data(), sizeof(twist));
    }
    if (ok && (block[20] || block[21])) {
      ok = write_bytes(GOAL_POSITION, block.data(), block.size());
    }
    if (ok) {
      ok = write_arm_profile();
    }
    if (!ok) {
      sent_ = false;  // send everything again
      return tolerate(write_misses_, "cannot write the wheel and joint goals");
    }
    sent_ = true;
    sent_goal_ = goal;
    sent_twist_ = twist;
    write_misses_ = 0;
    return return_type::OK;
  }

private:
  static int32_t to_tick(double rad) {return static_cast<int32_t>(std::lround(rad / TICK_TO_RAD + ZERO_TICK));}
  // Hidden sag: joint2 and joint3 bend under gravity behind their encoders (gear play and link flex), so the real arm
  // sits below the pose the servos report, by sag_ (rad per N m) x the gravity torque. A tape from the floor to the
  // fingertip at 12 poses (2026-12-04) put it 10-31 mm below the URDF + encoder pose; this model left 1.4 mm rms.
  // The states report the real pose and the goals aim the servos above the commanded one, so TF, MoveIt and the
  // camera frames see where the gripper is. The virtual board has no hidden sag: mode:=virtual leaves sag_ at 0.
  // The torque is the empty arm's: a held object adds its own sag.
  std::array<double, 4> arm_sag(const std::array<double, 4> & q) const
  {
    const auto t = gravity_torque(q[1], q[2], q[3]);
    return {0.0, sag_[0] * t[0], sag_[1] * t[1], 0.0};
  }
  std::array<double, 4> arm_state() const
  {
    std::array<double, 4> q{};
    for (size_t i = 0; i < ARM.size(); ++i) {
      q[i] = (get<int32_t>(PRESENT_POSITION + 4 * i) - ZERO_TICK) * TICK_TO_RAD;
    }
    const auto sag = arm_sag(q);  // at the encoder pose: the real one moves the sag by under 0.1 deg
    for (size_t i = 0; i < ARM.size(); ++i) {
      q[i] += sag[i];
    }
    return q;
  }
  double present_gripper() const
  {
    return (get<int32_t>(PRESENT_POSITION + 16) - ZERO_TICK) * TICK_TO_RAD * GRIPPER_M_PER_RAD + GRIPPER_ZERO_M;
  }

  // Little-endian control table items, like the board (x86 and aarch64 SBCs alike).
  template<typename T>
  T get(uint16_t address) const
  {
    T value;
    std::memcpy(&value, &table_[address], sizeof(T));
    return value;
  }
  // The firmware answers once it has booted or calibrated, and the virtual board does both on sim time, which can run
  // several times slower than the wall clock (Isaac GUI): ask for up to 15 s. A real board answers at once.
  // The misses while it is busy are expected: one line for them all, not a warning per try.
  bool read_table_patiently()
  {
    const auto start = std::chrono::steady_clock::now();
    quiet_ = true;
    bool ok = read_table();
    int tries = 1;
    for (; !ok && tries <= 30; ++tries) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      ok = read_table();
    }
    quiet_ = false;
    const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (ok) {
      RCLCPP_INFO(LOG, "board answered after %.1f s (%d tries)", waited, tries);
    } else {
      RCLCPP_ERROR(LOG, "board did not answer in %.1f s (%d tries)", waited, tries);
    }
    return ok;
  }

  // While active, a failure only counts a miss until MAX_MISSES in a row; before that (on_activate) it is an error.
  return_type tolerate(int & misses, const char * what)
  {
    if (!active_ || ++misses >= MAX_MISSES) {
      RCLCPP_ERROR(LOG, "%s", what);
      return return_type::ERROR;
    }
    RCLCPP_WARN(LOG, "%s (%d in a row, error at %d)", what, misses, MAX_MISSES);
    return return_type::OK;
  }
  // One instruction packet and its status packet, in place of the SDK's readTxRx/writeTxRx. After a timeout the
  // board still answers the timed-out request, so that late reply arrives during the next transaction: writeTxRx
  // then receives the 344-byte table into its 11-byte stack buffer and the process aborts (stack smashing), and
  // readTxRx would take an 11-byte write status as the table. Receive into a buffer that fits any packet and skip
  // status packets whose length is not the one this request gets.
  bool transact(uint8_t instruction, uint16_t address, const void * params, uint16_t n, uint16_t reply_n,
    uint8_t * reply, uint8_t * error)
  {
    const uint16_t length = n + 5;  // instruction, address (2), params, CRC (2)
    tx_[4] = ID;
    tx_[5] = length & 0xFF;
    tx_[6] = length >> 8;
    tx_[7] = instruction;
    tx_[8] = address & 0xFF;
    tx_[9] = address >> 8;
    std::memcpy(&tx_[10], params, n);
    int result = packet_->txPacket(port_.get(), tx_.data());  // clears the port first
    if (result != COMM_SUCCESS) {
      return fail(instruction, address, result);
    }
    port_->setPacketTimeout(static_cast<uint16_t>(reply_n + 11));
    do {
      result = packet_->rxPacket(port_.get(), rx_.data());  // one deadline for the whole loop
      if (result != COMM_SUCCESS) {
        return fail(instruction, address, result);
      }
    } while (rx_[4] != ID || (rx_[5] | rx_[6] << 8) != reply_n + 4);  // instruction, error, params, CRC (2)
    *error = rx_[8];
    if (*error != 0) {
      RCLCPP_WARN(LOG, "@%u: %s", address, packet_->getRxPacketError(*error));
      return false;
    }
    std::memcpy(reply, &rx_[9], reply_n);
    return true;
  }
  bool fail(uint8_t instruction, uint16_t address, int result)
  {
    if (quiet_) {
      return false;  // read_table_patiently counts them
    }
    RCLCPP_WARN(LOG, "%s @%u: %s", instruction == INST_READ ? "read" : "write", address,
      packet_->getTxRxResult(result));
    return false;
  }
  bool read_table()
  {
    const uint16_t n = TABLE_SIZE;
    std::array<uint8_t, TABLE_SIZE> reply;
    uint8_t error = 0;
    if (!transact(INST_READ, 0, &n, 2, TABLE_SIZE, reply.data(), &error)) {
      return false;  // keep the last good table
    }
    table_ = reply;
    return true;
  }
  bool write_bytes(uint16_t address, const void * data, uint16_t length)
  {
    uint8_t error = 0;
    return transact(INST_WRITE, address, data, length, 0, nullptr, &error);
  }
  template<typename T>
  bool write(uint16_t address, T value) {return write_bytes(address, &value, sizeof(T));}
  bool write_five(uint16_t address, int32_t joints, int32_t gripper)
  {
    const std::array<int32_t, 5> values = {joints, joints, joints, joints, gripper};
    return write_bytes(address, values.data(), sizeof(values));
  }
  void heartbeat() {write<uint8_t>(HEARTBEAT, heartbeat_++);}
  // Profile Acceleration / Velocity of joint1-4 from the arm_profile gpio (profile_controller): NaN (nothing sent
  // yet) keeps the present profile, a value below 0 means the hardware parameter. The gripper keeps its own.
  bool write_arm_profile()
  {
    const double acceleration = get_command("arm_profile/acceleration");
    const double velocity = get_command("arm_profile/velocity");
    if (!std::isfinite(acceleration) || !std::isfinite(velocity)) {
      return true;
    }
    const std::array<int, 2> profile = {acceleration < 0 ? profile_[0] : static_cast<int>(acceleration),
      velocity < 0 ? profile_[1] : static_cast<int>(velocity)};
    if (profile == arm_profile_) {
      return true;
    }
    const bool ok = write_five(PROFILE_ACCELERATION, profile[0], profile_[2]) &&
      write<uint8_t>(PROFILE_ACCELERATION_WRITE, 1) &&
      write_five(PROFILE_VELOCITY, profile[1], profile_[3]) && write<uint8_t>(PROFILE_VELOCITY_WRITE, 1);
    if (ok) {
      arm_profile_ = profile;
      RCLCPP_INFO(LOG, "arm profile: acceleration %d, velocity %d", profile[0], profile[1]);
    }
    return ok;
  }
  void stop_wheels() {write_bytes(CMD_VEL, std::array<int32_t, 6>{}.data(), 24);}

  std::unique_ptr<dynamixel::PortHandler> port_;
  dynamixel::PacketHandler * packet_ = nullptr;  // a static singleton of the SDK
  std::array<uint8_t, TABLE_SIZE> table_{};
  // Packet buffers: a header and length that fit any write here, and the largest length a status packet can
  // announce (the SDK's 1024-byte limit plus the 7 header bytes) so a stray packet cannot overrun them.
  std::array<uint8_t, 64> tx_{0xFF, 0xFF, 0xFD, 0x00};
  std::array<uint8_t, 1100> rx_{};
  std::array<int, 4> profile_{};  // joints acceleration, joints velocity, gripper acceleration, gripper velocity
  uint8_t heartbeat_ = 0;
  bool active_ = false;
  int read_misses_ = 0, write_misses_ = 0;
  bool sent_ = false;  // sent_goal_ and sent_twist_ are on the board
  std::array<int32_t, 5> sent_goal_{};
  std::array<int32_t, 6> sent_twist_{};
  std::array<int, 2> arm_profile_{};  // on the board: acceleration, velocity of joint1-4
  std::array<double, 2> sag_{};  // hidden sag of joint2, joint3: rad per N m of gravity torque
  double imu_calibration_wait_s_ = 3.0;  // wall s after the IMU re-calibration command before polling the board
  bool quiet_ = false;  // read_table_patiently: the board is busy (booting, calibrating), misses are expected
};

}  // namespace waffle_hardware

PLUGINLIB_EXPORT_CLASS(waffle_hardware::OpenCRSystem, hardware_interface::SystemInterface)
