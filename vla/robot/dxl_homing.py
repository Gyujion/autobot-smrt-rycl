#!/usr/bin/env python3
"""dxl_homing.py : 팔 모터(ID 11~15) Homing Offset(EEPROM 20) 백업·변경·복구

왜: LogiCat arm_homing 으로 pa24 모터 영점이 바뀌어(12/8 확인: 11=+1008, 14=-514, 15=+1024)
    ROS(turtlebot3_manipulation) 기준과 90° 어긋남 → 공장값 0으로 되돌려 ROS 기준을 복구한다.
어디서: 팔로워 Pi, OpenCR = usb_to_dxl 펌웨어, armdash·ROS 브링업 끈 상태
필요: ~/logicat-teleop (crc16, open_port)

  python3 dxl_homing.py                         # 읽기만 + 백업 파일 저장 (쓰지 않음)
  python3 dxl_homing.py --zero --apply          # 백업 → 토크 끔 → 11~15 Homing Offset = 0 → 다시 읽어 확인
  python3 dxl_homing.py --restore 백업.json --apply   # 백업 값으로 되돌리기(리더-팔로워 상태 복귀)

주의: 쓰는 동안 토크가 꺼짐 → 팔을 손으로 받칠 것. --apply 없으면 아무것도 쓰지 않음.
"""
import argparse, datetime, json, os, struct, sys, time

sys.path.insert(0, os.path.expanduser('~/logicat-teleop/logicat_teleop'))
from leader_follower import crc16, open_port  # noqa: E402

IDS = [11, 12, 13, 14, 15]
ADDR_HOMING, ADDR_TORQUE = 20, 64


def tx(s, i, instr, params=b''):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, i]) + struct.pack('<H', len(params) + 3) + bytes([instr]) + params
    s.reset_input_buffer()
    s.write(body + struct.pack('<H', crc16(body)))
    h = s.read(9)
    if len(h) < 9 or h[:4] != b'\xff\xff\xfd\x00':
        return None, None
    rest = s.read(struct.unpack('<H', h[5:7])[0] - 2)
    return h[8], rest[:-2]


def read_homing(s):
    out = {}
    for i in IDS:
        e, d = tx(s, i, 0x02, struct.pack('<HH', ADDR_HOMING, 4))
        out[i] = struct.unpack('<i', d)[0] if e is not None and d and len(d) == 4 else None
    return out


def write(s, i, addr, data):
    e, _ = tx(s, i, 0x03, struct.pack('<H', addr) + data)
    return e


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--zero', action='store_true', help='11~15 Homing Offset = 0')
    ap.add_argument('--restore', help='백업 json 값으로 되돌림')
    ap.add_argument('--apply', action='store_true', help='실제로 씀(없으면 계획만 출력)')
    a = ap.parse_args()

    s = open_port(None)
    cur = read_homing(s)
    print('현재 Homing Offset:', {k: (f'{v} ({v * 0.088:+.1f}°)' if v is not None else '응답 없음') for k, v in cur.items()})
    if any(v is None for v in cur.values()):
        sys.exit('응답 없는 모터가 있음 → 중단(펌웨어 usb_to_dxl·전원 확인)')
    bk = os.path.expanduser(f"~/dxl_homing_backup_{datetime.datetime.now():%m%d_%H%M%S}.json")
    json.dump({'time': datetime.datetime.now().isoformat(timespec='seconds'), 'homing': cur}, open(bk, 'w'), indent=1)
    print('백업 저장:', bk)

    if a.restore:
        target = {int(k): int(v) for k, v in json.load(open(os.path.expanduser(a.restore)))['homing'].items()}
    elif a.zero:
        target = {i: 0 for i in IDS}
    else:
        return
    print('목표:', target)
    if not a.apply:
        print('--apply 없음: 쓰지 않음')
        return
    input('팔을 손으로 받친 뒤 엔터(토크가 꺼집니다). 중단 Ctrl+C ')
    for i in IDS:
        write(s, i, ADDR_TORQUE, b'\x00')
    time.sleep(0.2)
    for i, v in target.items():
        e = write(s, i, ADDR_HOMING, struct.pack('<i', v))
        print(f'ID {i}: {cur[i]} → {v}  상태 {e if e is None else hex(e)}')
    time.sleep(0.2)
    after = read_homing(s)
    ok = all(after[i] == target[i] for i in target)
    print('다시 읽음:', after, '→ 일치' if ok else '→ ❗불일치')
    with open(os.path.expanduser('~/dxl_homing_log.jsonl'), 'a') as f:
        f.write(json.dumps({'time': datetime.datetime.now().isoformat(timespec='seconds'), 'before': cur,
                            'target': target, 'after': after, 'ok': ok, 'backup': bk}) + '\n')


if __name__ == '__main__':
    main()
