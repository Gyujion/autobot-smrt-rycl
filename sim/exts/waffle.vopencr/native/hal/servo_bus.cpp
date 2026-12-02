// DYNAMIXEL TTL bus behind OpenCR Serial3: seven XM430 servos answering Protocol 2.0 at the wire level
// (PING, READ, WRITE, SYNC_READ, SYNC_WRITE - what Dynamixel2Arduino's master sends for this firmware).
// Each servo keeps an XM430 control table and its own motion profile; the plant (Isaac or the kinematic stand-in)
// only follows the setpoint and reports present position / velocity / current.
#include <cmath>
#include <cstring>
#include <deque>
#include <vector>

#include "sim.h"

namespace sim {

std::mutex mutex;
Servo servos[N_SERVOS];
Imu imu;
bool kinematic = true;

namespace {
// XM430 control table addresses (e-Manual)
enum : uint16_t {
  MODEL = 0, FW_VER = 6, ID_ = 7, BAUD = 8, RETURN_DELAY = 9, DRIVE_MODE = 10, OP_MODE = 11,
  TORQUE = 64, LED = 65, STATUS_RETURN = 68, HW_ERROR = 70,
  GOAL_CURRENT = 102, GOAL_VELOCITY = 104, PROFILE_ACC = 108, PROFILE_VEL = 112, GOAL_POSITION = 116,
  MOVING = 122, PRESENT_CURRENT = 126, PRESENT_VELOCITY = 128, PRESENT_POSITION = 132,
  PRESENT_VOLTAGE = 144, PRESENT_TEMP = 146,
};
constexpr double RAD_PER_TICK = 2 * M_PI / 4096;
constexpr double RAD_S_PER_VEL = 0.229 * 2 * M_PI / 60;          // velocity unit 0.229 rpm
constexpr double RAD_S2_PER_ACC = 214.577 * 2 * M_PI / 3600;     // velocity-based profile acceleration unit
constexpr double A_PER_CURRENT = 0.00269;                         // current unit 2.69 mA

std::deque<uint8_t> rx;   // servos -> master
std::vector<uint8_t> tx;  // master -> servos, until a whole packet is in

int32_t get32(const uint8_t *t, int a) { int32_t v; memcpy(&v, t + a, 4); return v; }
void put32(uint8_t *t, int a, int32_t v) { memcpy(t + a, &v, 4); }
void put16(uint8_t *t, int a, int16_t v) { memcpy(t + a, &v, 2); }

uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005) : (uint16_t)(crc << 1);
  }
  return crc;
}

void status(uint8_t id, uint8_t err, const uint8_t *params, size_t n) {
  std::vector<uint8_t> body = {0x55, err};
  body.insert(body.end(), params, params + n);
  std::vector<uint8_t> stuffed;  // byte stuffing FF FF FD -> FF FF FD FD
  for (size_t i = 0; i < body.size(); ++i) {
    stuffed.push_back(body[i]);
    size_t k = stuffed.size();
    if (k >= 3 && stuffed[k - 3] == 0xFF && stuffed[k - 2] == 0xFF && stuffed[k - 1] == 0xFD) stuffed.push_back(0xFD);
  }
  std::vector<uint8_t> pkt = {0xFF, 0xFF, 0xFD, 0x00, id, (uint8_t)((stuffed.size() + 2) & 0xFF),
                              (uint8_t)((stuffed.size() + 2) >> 8)};
  pkt.insert(pkt.end(), stuffed.begin(), stuffed.end());
  uint16_t c = crc16(pkt.data(), pkt.size());
  pkt.push_back((uint8_t)c);
  pkt.push_back((uint8_t)(c >> 8));
  rx.insert(rx.end(), pkt.begin(), pkt.end());
}

Servo *find(uint8_t id) {
  for (auto &s : servos)
    if (s.id == id) return &s;
  return nullptr;
}

void write_table(Servo &s, uint16_t addr, const uint8_t *data, size_t n) {
  for (size_t i = 0; i < n && addr + i < sizeof(s.table); ++i) {
    uint16_t a = addr + i;
    if (a < TORQUE && s.table[TORQUE]) continue;  // EEPROM area is locked while torque is on
    if (a == TORQUE && data[i] && !s.table[TORQUE]) {  // torque on: hold where it is
      s.setpoint_pos = s.present_pos;
      s.setpoint_vel = 0;
    }
    s.table[a] = data[i];
  }
}

void refresh_present(Servo &s) {
  int32_t pos = (int32_t)std::lround(s.present_pos / RAD_PER_TICK) + (s.mode == 1 ? 0 : 2048);
  put32(s.table, PRESENT_POSITION, pos);
  put32(s.table, PRESENT_VELOCITY, (int32_t)std::lround(s.present_vel / RAD_S_PER_VEL));
  put16(s.table, PRESENT_CURRENT, (int16_t)std::lround(s.present_current / A_PER_CURRENT));
}

void handle(uint8_t id, uint8_t inst, const uint8_t *p, size_t n) {
  std::lock_guard<std::mutex> lock(mutex);
  switch (inst) {
    case 0x01:  // PING (broadcast: every servo answers in ID order)
      for (auto &s : servos)
        if (id == 0xFE || s.id == id) {
          uint8_t prm[3] = {s.table[MODEL], s.table[MODEL + 1], s.table[FW_VER]};
          status(s.id, 0, prm, 3);
        }
      break;
    case 0x02:  // READ addr(2) len(2)
      if (Servo *s = find(id); s && n == 4) {
        uint16_t a = p[0] | p[1] << 8, len = p[2] | p[3] << 8;
        refresh_present(*s);
        if (a + len <= sizeof(s->table)) status(s->id, 0, s->table + a, len);
        else status(s->id, 0x07, nullptr, 0);  // data length error
      }
      break;
    case 0x03:  // WRITE addr(2) data
      if (Servo *s = find(id); s && n > 2) {
        write_table(*s, p[0] | p[1] << 8, p + 2, n - 2);
        status(s->id, 0, nullptr, 0);
      }
      break;
    case 0x82:  // SYNC_READ addr(2) len(2) id...
      if (n > 4) {
        uint16_t a = p[0] | p[1] << 8, len = p[2] | p[3] << 8;
        for (size_t i = 4; i < n; ++i)
          if (Servo *s = find(p[i]); s && a + len <= sizeof(s->table)) {
            refresh_present(*s);
            status(s->id, 0, s->table + a, len);
          }
      }
      break;
    case 0x83:  // SYNC_WRITE addr(2) len(2) [id data(len)]...
      if (n > 4) {
        uint16_t a = p[0] | p[1] << 8, len = p[2] | p[3] << 8;
        for (size_t i = 4; i + 1 + len <= n; i += 1 + len)
          if (Servo *s = find(p[i])) write_table(*s, a, p + i + 1, len);
      }
      break;
    default:
      break;  // not used by this firmware
  }
}
}  // namespace

void bus_write(const uint8_t *buf, size_t len) {
  tx.insert(tx.end(), buf, buf + len);
  for (;;) {
    size_t h = 0;
    while (h + 4 <= tx.size() && !(tx[h] == 0xFF && tx[h + 1] == 0xFF && tx[h + 2] == 0xFD && tx[h + 3] == 0x00)) ++h;
    tx.erase(tx.begin(), tx.begin() + h);
    if (tx.size() < 7) return;
    size_t total = 7 + (tx[5] | tx[6] << 8);
    if (tx.size() < total) return;
    std::vector<uint8_t> pkt(tx.begin(), tx.begin() + total);
    tx.erase(tx.begin(), tx.begin() + total);
    if (crc16(pkt.data(), total - 2) != (uint16_t)(pkt[total - 2] | pkt[total - 1] << 8)) continue;
    std::vector<uint8_t> body;  // instruction + parameters, stuffing removed
    for (size_t i = 7; i < total - 2; ++i) {
      body.push_back(pkt[i]);
      size_t k = body.size();
      if (k >= 4 && body[k - 4] == 0xFF && body[k - 3] == 0xFF && body[k - 2] == 0xFD && body[k - 1] == 0xFD) body.pop_back();
    }
    if (!body.empty()) handle(pkt[4], body[0], body.data() + 1, body.size() - 1);
  }
}

int bus_available() { return (int)rx.size(); }
int bus_read() {
  if (rx.empty()) return -1;
  int c = rx.front();
  rx.pop_front();
  return c;
}

void servos_init(const double start[5]) {
  const uint8_t ids[N_SERVOS] = {1, 2, 11, 12, 13, 14, 15};
  std::lock_guard<std::mutex> lock(mutex);
  for (int i = 0; i < N_SERVOS; ++i) {
    Servo &s = servos[i];
    memset(s.table, 0, sizeof(s.table));
    s.id = ids[i];
    s.model = i < 2 ? 1030 : 1020;
    s.mode = i < 2 ? 1 : (i == 6 ? 5 : 3);
    s.table[MODEL] = (uint8_t)s.model;
    s.table[MODEL + 1] = (uint8_t)(s.model >> 8);
    s.table[FW_VER] = 48;
    s.table[ID_] = s.id;
    s.table[BAUD] = 3;  // 1 Mbps
    s.table[OP_MODE] = s.mode;
    s.table[STATUS_RETURN] = 2;
    s.table[PRESENT_TEMP] = 35;
    put16(s.table, PRESENT_VOLTAGE, 120);
    s.present_pos = s.setpoint_pos = i < 2 ? 0.0 : start[i - 2];
    s.present_vel = s.setpoint_vel = 0;
    put32(s.table, GOAL_POSITION, (int32_t)std::lround(s.present_pos / RAD_PER_TICK) + 2048);  // power-on: goal = present
    refresh_present(s);
  }
}

void servos_step(double dt) {
  if (dt <= 0) return;
  std::lock_guard<std::mutex> lock(mutex);
  for (auto &s : servos) {
    const double amax = (uint32_t)get32(s.table, PROFILE_ACC) * RAD_S2_PER_ACC;  // 0 = unlimited
    if (!s.table[TORQUE]) {
      s.setpoint_pos = s.present_pos;
      s.setpoint_vel = 0;
    } else if (s.mode == 1) {  // velocity mode
      const double goal = get32(s.table, GOAL_VELOCITY) * RAD_S_PER_VEL;
      s.setpoint_vel = amax > 0 ? s.setpoint_vel + std::max(-amax * dt, std::min(amax * dt, goal - s.setpoint_vel)) : goal;
      s.setpoint_pos += s.setpoint_vel * dt;
    } else {  // position modes: trapezoid toward Goal Position (velocity-based profile, 0 = unlimited)
      // ponytail: replans every step instead of the servo's per-goal profile; use the e-Manual profile equations
      // if motion timing has to match exactly.
      const double goal = (get32(s.table, GOAL_POSITION) - 2048) * RAD_PER_TICK;
      const double vmax = (uint32_t)get32(s.table, PROFILE_VEL) * RAD_S_PER_VEL;
      const double d = goal - s.setpoint_pos;
      if (vmax <= 0 && amax <= 0) {
        s.setpoint_pos = goal;
        s.setpoint_vel = 0;
      } else {
        double lim = vmax > 0 ? vmax : INFINITY;
        if (amax > 0) lim = std::min(lim, std::sqrt(2 * amax * std::fabs(d)));
        const double target = std::copysign(lim, d);
        s.setpoint_vel = amax > 0 ? s.setpoint_vel + std::max(-amax * dt, std::min(amax * dt, target - s.setpoint_vel)) : target;
        if (std::fabs(s.setpoint_vel * dt) >= std::fabs(d)) {
          s.setpoint_pos = goal;
          s.setpoint_vel = 0;
        } else {
          s.setpoint_pos += s.setpoint_vel * dt;
        }
      }
    }
    if (kinematic) {
      s.present_vel = s.setpoint_vel;
      s.present_pos = s.setpoint_pos;
    }
    s.table[MOVING] = std::fabs(s.present_vel) > RAD_S_PER_VEL;
  }
}

}  // namespace sim
