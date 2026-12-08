#!/usr/bin/env python3
"""dxl_clear.py : 팔 모터(ID 11~15) 상태 읽기 + 하드웨어 오류(과부하 등) 난 모터만 재부팅

언제: armdash가 `RuntimeError: ID 14 error 0x80`처럼 멈추거나, 대시보드에 모터 경고가 뜰 때
어디서: 팔로워 Pi (OpenCR가 usb_to_dxl 펌웨어일 때. armdash·ROS 드라이버는 끈 상태)
필요: ~/logicat-teleop (crc16, open_port 사용)

  python3 dxl_clear.py            # 읽기 + 오류 모터만 재부팅
  python3 dxl_clear.py --no-reboot  # 읽기만

주의: 재부팅한 모터는 토크가 꺼짐(팔이 처질 수 있으니 받칠 것). EEPROM은 쓰지 않음.
읽는 값: Homing Offset(20, 영점 보정 pulse·도), Operating Mode(11), Drive Mode(10, bit2=시간 기준 profile), Hardware Error(70), Profile Acc/Vel(108/112), 온도(146), 위치(132)
"""
import argparse, os, struct, sys, time

sys.path.insert(0, os.path.expanduser('~/logicat-teleop/logicat_teleop'))
from leader_follower import crc16, open_port  # noqa: E402

BITS = {0: '입력 전압', 2: '과열', 3: '엔코더', 4: '전기 충격', 5: '과부하'}


def tx(s, i, instr, params=b''):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, i]) + struct.pack('<H', len(params) + 3) + bytes([instr]) + params
    s.reset_input_buffer()
    s.write(body + struct.pack('<H', crc16(body)))
    h = s.read(9)
    if len(h) < 9 or h[:4] != b'\xff\xff\xfd\x00':
        return None, None
    rest = s.read(struct.unpack('<H', h[5:7])[0] - 2)
    return h[8], rest[:-2]


def rd(s, i, addr, n):
    return tx(s, i, 0x02, struct.pack('<HH', addr, n))


def show(s, tag):
    print(f'--- {tag}')
    for i in [11, 12, 13, 14, 15]:
        e, hw = rd(s, i, 70, 1)
        if e is None:
            print(f'ID {i}: 응답 없음')
            continue
        _, dm = rd(s, i, 10, 1)
        _, t = rd(s, i, 146, 1)
        _, p = rd(s, i, 132, 4)
        _, ac = rd(s, i, 108, 4)
        _, ve = rd(s, i, 112, 4)
        _, ho = rd(s, i, 20, 4)
        _, om = rd(s, i, 11, 1)
        hwv = hw[0] if hw else 0
        why = [n for b, n in BITS.items() if hwv >> b & 1]
        mode = ('시간' if dm and dm[0] & 4 else '속도') if dm else '?'
        u = lambda b, f='<i': struct.unpack(f, b)[0] if b else '?'
        print(f"ID {i}: 상태 0x{e:02x}, 하드웨어 오류 0x{hwv:02x} {why or '없음'}, 온도 {t[0] if t else '?'}°C, "
              f"위치 {u(p)}, profile {mode} 기준 acc {u(ac)} vel {u(ve)}, "
              f"Homing Offset {u(ho)} ({u(ho) * 0.088 if ho else '?'}°), Operating Mode {om[0] if om else '?'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--no-reboot', action='store_true')
    a = ap.parse_args()
    s = open_port(None)
    show(s, '현재')
    if a.no_reboot:
        return
    hit = False
    for i in [11, 12, 13, 14, 15]:
        e, _ = rd(s, i, 70, 1)
        if e and e & 0x80:
            print(f'ID {i} 재부팅')
            tx(s, i, 0x08)
            hit = True
    if hit:
        time.sleep(1.0)
        show(s, '재부팅 후 (재부팅한 모터는 토크 꺼짐)')


if __name__ == '__main__':
    main()
