# firmware

실물 OpenCR에 펌웨어를 올린다. 펌웨어 소스는 이 폴더에 있다: `vendor/`(ROBOTIS 원본, 고치지 않음)와 `waffle.patch`(우리 수정). `flash.sh`가 원본에 패치를 적용해 빌드한다. sim 브랜치의 가상 OpenCR도 같은 소스를 빌드하므로 실물과 가상 보드가 같은 펌웨어를 돈다. 펌웨어를 고칠 때는 `vendor/`가 아니라 `waffle.patch`를 고친다. 빌드 전에 vendored 소스가 바뀌지 않았는지 `VENDOR.sha256`으로 확인한다.

## 준비 (처음 한 번)

arduino-cli와 OpenCR 1.5.3 보드 패키지(`OpenCR:OpenCR:OpenCR`)가 필요하다. arduino-cli 설치 뒤:

```bash
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/arduino/opencr_release/package_opencr_index.json
arduino-cli core update-index
arduino-cli core install OpenCR:OpenCR@1.5.3
```

`arduino-cli core list`에 `OpenCR:OpenCR 1.5.3`이 보이면 된다.

## 업로드

1. bringup을 끄고, Arduino IDE 시리얼 모니터도 닫는다(포트를 잡고 있으면 업로드가 실패한다).
2. OpenCR을 USB로 PC(또는 Pi)에 연결한다. 보통 `/dev/ttyACM0`로 잡힌다.
3. 레포 루트에서 실행한다. 보드 IMU 보정값을 반드시 넣는다(아래 "IMU 보정").

```bash
IMU_ACC_BIAS="x y z" firmware/flash.sh /dev/ttyACM0
```

업로드하는 동안 서보 torque가 풀려 팔이 처진다. 팔을 받쳐 두거나 stow 자세로 내려 둔다.

## IMU 보정

펌웨어는 gyro만 스스로 보정하고 가속도 offset은 보정하지 않는다. 그래서 `flash.sh`가 빌드할 때 `IMU_ACC_BIAS`(x y z, ADC count)를 넣어 펌웨어에서 빼게 했다.

**기본값 `262 -144 1058`은 송정혁 로봇의 OpenCR 보드에서 잰 값이다.** 보드마다 offset이 다르므로, 다른 보드는 아래 순서로 직접 재서 넣는다. `IMU_ACC_BIAS`를 안 주면 기본값이 들어가 다른 보드에서는 오히려 틀어진다.

### 재는 법

1. 보정 없이 올린다. 이미 보정된 펌웨어로 재면 보정이 두 번 들어간다.

   ```bash
   IMU_ACC_BIAS="0 0 0" firmware/flash.sh /dev/ttyACM0
   ```

2. bringup을 띄우고 로봇을 평평한 책상에 둔 채 10초 이상 가만히 둔다. `/imu`의 `linear_acceleration` 평균을 기록한다(A).
3. 같은 자리에서 로봇을 수직축으로 180° 돌려 놓고 다시 평균을 기록한다(B).
4. offset을 계산한다. 두 값의 평균을 내면 책상 기울기가 상쇄된다.
   - x offset = (A.x + B.x) / 2
   - y offset = (A.y + B.y) / 2
   - z offset = (A.z + B.z) / 2 − 9.80665
5. m/s²를 ADC count로 바꾼다. ±2 g 범위에서 16384 count = 1 g이므로 1 count = 9.80665 / 16384 ≈ 0.000599 m/s², 즉 **count = offset(m/s²) × 1670.7** (반올림한 정수).
6. 그 값으로 다시 올린다.

   ```bash
   IMU_ACC_BIAS="<x> <y> <z>" firmware/flash.sh /dev/ttyACM0
   ```

7. 확인: 정지 상태에서 `/imu` 가속도가 약 (0, 0, 9.81) m/s², roll/pitch가 0.2° 이내면 된다.

예 (기본값의 근거, 2026-11-29): offset (0.157, −0.086, 0.633) m/s² → (262, −144, 1058) count. 보정 후 (−0.004, −0.023, 9.803) m/s², roll/pitch −0.14°/0.02°.

`/imu` 평균은 예를 들어 이렇게 낸다(bringup을 띄운 셸에서, 10초 동안 받은 값의 평균):

```bash
python3 -c "
import rclpy, numpy as np, time
from sensor_msgs.msg import Imu
rclpy.init(); n = rclpy.create_node('imu_mean'); a = []
n.create_subscription(Imu, '/imu', lambda m: a.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]), 50)
t = time.time()
while time.time() - t < 10: rclpy.spin_once(n, timeout_sec=0.1)
print(len(a), np.mean(a, axis=0))"
```

## 원본 펌웨어와 다른 점

| 변경 | 위치 |
| --- | --- |
| 서보 갱신 10 ms(원본 20 ms), 전류·속도·위치를 sync read 한 번으로 | `waffle.patch` |
| 가속도 offset 보정 | `waffle.patch`(hook), `flash.sh`의 `IMU_ACC_BIAS`(값) |
| 부팅 멜로디 끔, 12 V를 끌 때 저전압 경고음 끔 | `flash.sh`(실물만) |
