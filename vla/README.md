# vla/ — SmolVLM2 · SmolVLA 파인튜닝과 로봇 시범 도구

AUTOBOT 재활용품 분리수거 프로젝트에서 **물품 종류 판별(VLM)** 과 **집기 동작(VLA)** 을 맡는 폴더입니다.

| 역할 | 모델 | 실행 위치 |
|---|---|---|
| 종류 판별 (can / plastic bottle / paper / nothing) | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` | 노트북 |
| 집기 행동 생성 | `lerobot/smolvla_base` → 우리 시범으로 파인튜닝 | 학습: 노트북(짧은 시험)·Colab(본 학습) |
| 시범 수집·주차 | `robot/` 스크립트 (ROS 2) | 로봇(라즈베리파이) |

담당: 정수용 (Fine-tuning) · 작업 브랜치 `feat/vla-finetune` → `develop`

## 폴더 구조

```text
vla/
├── setup_env.sh               # SmolVLA 학습·추론 venv(.venv) 설치
├── requirements.lock.txt      # 위 venv 버전 고정
├── setup_vlm_env.sh           # SmolVLM2 전용 venv(.venv_vlm) 설치
├── requirements_vlm.lock.txt  # 위 venv 버전 고정
├── vlm_check_d435.py          # D435 실시간 영상으로 SmolVLM2 종류 판별 정확도 측정
└── robot/                     # 로봇(파이)에서 실행
    ├── env_dev.bash           # develop 스택 환경 변수
    ├── start_robot_dev.sh     # develop 스택 bringup 실행, Ctrl+C 시 주차 후 종료
    ├── park.py                # 팔을 주차 자세로 천천히 이동
    ├── park_pose_dev.yaml     # 주차 자세 = SRDF stow
    ├── jog_arm.py             # 키보드 관절 조그 + 자세 저장
    └── demo_pick.py           # waypoint 자동 시범 1회 = 에피소드 1개 (+ ros2 bag 녹화)
```

## 1. 노트북 환경 (학습·추론)

검증 환경: Ubuntu 24.04, RTX 5060 Laptop 8 GB(sm_120), Python 3.12, `uv`

| venv | 주요 버전 | 설치 |
|---|---|---|
| `.venv` (SmolVLA) | lerobot 0.7.0 [smolvla, training, peft], torch 2.11.0+cu128, transformers 5.22.2, peft 0.22.0 | `bash setup_env.sh` |
| `.venv_vlm` (SmolVLM2) | torch 2.11.0+cu128, transformers 5.24.1, accelerate 1.16.0, peft 0.22.0 | `bash setup_vlm_env.sh` |

- 두 모델의 transformers 버전이 달라 **venv를 분리**합니다.
- ROS 2 `setup.bash`를 source하지 않은 셸에서 설치·실행합니다(ROS Python과 섞임 방지).
- 설치 스크립트가 sm_120 지원과 CUDA 동작을 확인하고, 모델 가중치를 미리 받습니다.
- 버전을 똑같이 맞추려면 lock 파일을 사용합니다: `uv pip install -r requirements.lock.txt`
- HF 로그인이 필요하면 `hf auth login`을 직접 실행합니다. **토큰은 코드·로그에 넣지 않습니다.**
- `.venv`, `.venv_vlm`, `results/`, 가중치 파일(`*.pt`, `*.safetensors` 등)은 커밋하지 않습니다.

### SmolVLM2 판별 시험 (`vlm_check_d435.py`)

D435를 노트북 USB에 연결하고 실행합니다. 추가 필요: `pyrealsense2`, `opencv-python`. VRAM 약 1.0~1.3 GiB(bf16).

```bash
source .venv_vlm/bin/activate
python vlm_check_d435.py --note "desk, room light, ~30cm"
```

- `--interval` 초마다 전체 화면을 보고 4개 중 하나로 답합니다(박스 검출 없음).
- 키: `1` can · `2` plastic bottle · `3` paper · `4` nothing · `0` 정답 없음(표시만) · `space` 일시정지 · `q` 종료
- 정답 키를 누르면 `--settle`초 기다린 뒤 채점하고, 클래스당 `--per-class`회가 차면 자동으로 멈춥니다.
- 결과: `results/vlm_check/<시각>/` (`trials.jsonl`, `frames/`, `summary.json` = 정확도·혼동행렬)

## 2. 로봇(파이) 실행

develop 스택(`waffle_bringup`)을 `~/autobot_ws`에 빌드한 상태를 기준으로 합니다. LiDAR 드라이버(`coin_d4_driver`)가 기존 `~/waffle_mpx`에 있어서 `env_dev.bash`가 두 워크스페이스를 차례로 source합니다(`ROS_DOMAIN_ID=24`, `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`).

`robot/` 파일은 파이 홈(`~/`)에 복사해서 씁니다. 파이에는 GitHub 토큰을 두지 않으므로 노트북에서 전달합니다.

```bash
# 노트북
git archive HEAD vla/robot | ssh <파이> "tar -x --strip-components=2 -C ~"
```

### 켜기·끄기

```bash
sudo systemctl stop tb3-bringup    # 부팅 시 자동 실행되는 기존 스택이 있으면 끄기
tmux new -s robot
~/start_robot_dev.sh               # 켜면 팔이 stow 자세로 이동
# Ctrl+C → stow로 주차 후 종료 (주차 중 Ctrl+C 한 번 더 = 즉시 종료)
```

다른 창에서는 먼저 `source ~/env_dev.bash`.

**끌 때는 반드시 주차 후 종료합니다.** 토크가 꺼지면 팔이 떨어집니다. 따로 주차만 하려면:

```bash
python3 ~/park.py --file ~/park_pose_dev.yaml --sec 5
```

### 자세 저장 (`jog_arm.py`)

```bash
python3 ~/jog_arm.py
```

| 키 | 동작 |
|---|---|
| `q`/`a` `w`/`s` `e`/`d` `r`/`f` | joint1~4 +/− |
| `t`/`g` | 그리퍼 열기/닫기 |
| `z`/`x` | 이동 폭 작게/크게 (0.01 / 0.03 / 0.08 rad) |
| `o` | 현재 목표 자세를 이름 붙여 `~/autobot_poses.yaml`에 저장 |
| `p` | 현재 목표 출력 |

- 측정값이 아니라 **내부 목표값에 더한 절대 목표**를 보내므로 joint3 처짐이 쌓이지 않습니다.
- `demo_pick.py`에 필요한 자세 이름: `ready`, `p<N>_pre_grasp`, `p<N>_grasp`, `p<N>_lift` (N = 위치 번호)

### 시범 수집 (`demo_pick.py`)

순서: 열기 → ready → pre_grasp → grasp → 닫기 → lift → 2초 유지 **[녹화 끝]** → 내려놓기 → 열기 → ready

```bash
python3 ~/demo_pick.py --pos 1 --item can --dry                          # 동작만 확인
python3 ~/demo_pick.py --pos 1 --item can --cond normal --record         # 녹화
python3 ~/demo_pick.py --pos 1 --item can --dry --speed 0.5              # 반 속도
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--pos` | (필수) | 위치 번호 |
| `--item` | `can` | `can` / `pet` / `paper` → 명령문 `pick up the can` / `pick up the plastic bottle` / `pick up the paper` |
| `--cond` | `normal` | `normal` / `crushed` |
| `--mode` | `train` | `practice` / `train` / `eval_unit` / `eval_full` (녹화하지 않으면 `practice`로 기록) |
| `--record` / `--dry` | – | 녹화 / 녹화 없이 동작만 (같이 쓸 수 없음) |
| `--speed` | 1.0 | 0.5 = 두 배 느리게 |
| `--jitter` | 0.03 | ready·pre_grasp의 joint1·2를 ±rad 무작위로 흔들어 다양성 추가 |
| `--grip-open` / `--grip-close` | 0.0189 / −0.001 | 그리퍼 목표(m). 완전 닫힘(−0.0063)은 모터에 힘이 계속 걸려 쓰지 않음 |
| `--t-grasp` | 2.5 | pre_grasp → grasp 내려가는 시간(초) |
| `--topics` | 아래 참고 | 녹화 토픽 |

기본 녹화 토픽(`ros2 bag record -s mcap`, 파이에서 녹화):

```text
/camera/wrist/color/image_raw/compressed            /camera/wrist/color/camera_info
/camera/wrist/aligned_depth_to_color/image_raw/compressedDepth
/camera/wrist/aligned_depth_to_color/camera_info
/joint_states  /tf  /tf_static
/autobot/cmd       # 보낸 절대 목표값(JointState)
/autobot/episode   # 에피소드 메타(JSON, latched)
```

출력: `~/demos/<에피소드 ID>/` (bag), `~/demos/meta.jsonl` (모든 회차 한 줄씩)

- 에피소드 ID: `<MMDD>_<item>_<cond>_p<N>_<번호>`
- meta에는 모드·물품·명령문·속도·jitter·보낸 명령·잡은 뒤 측정값·결과(`success`/`fail`/`unknown`/`aborted`)·중단 단계·경고를 남깁니다.
- **실패·중단 회차도 기록합니다**(성공률 분모 포함).

## 3. 안전 장치

모든 로봇 스크립트는 전송 전에 관절 범위를 검사하고, 범위 밖이면 **보내지 않고 사유를 출력**합니다.

| 관절 | 허용 범위 | 비고 |
|---|---|---|
| joint1 | −2.797 ~ 2.797 rad | 기존 URDF ∩ develop URDF, 안쪽 여유 0.03 rad |
| joint2 | −1.761 ~ 1.541 rad | 〃 |
| joint3 | −0.912 ~ 1.352 rad | 〃 |
| joint4 | −1.470 ~ 2.012 rad | develop에서 하한 −1.5로 변경 |
| gripper_left_joint | −0.0063 ~ 0.019 m | −0.0063 = 완전 닫힘 |

`park.py`는 현재 자세와 목표가 2.5 rad 넘게 차이 나면 거부합니다(잘못된 자세 파일 방지).

## 4. SmolVLA 입출력 명세 v0 (진행 중)

- 영상: 손목 D435 컬러 `/camera/wrist/color/image_raw` → `camera1` (640×480, 15 Hz). 정면 파이 캠 `camera2` 추가 예정
- state(5) = joint1~4(rad) + gripper_left_joint(m) 측정값
- action(5) = 같은 순서의 **절대 목표값**
- 명령문 3개 고정 (위 `--item` 표)
- 에피소드 = ready 이후 ~ lift 후 2초 유지 (약 8초, 최대 20초)
- 학습과 실행의 카메라 위치·해상도·fps·명령문을 같게 유지합니다.

## 다음 작업

- [ ] bag → LeRobot 데이터셋 변환 스크립트
- [ ] 로컬 짧은 학습 → Colab 본 학습
- [ ] 추론 노드 + 어댑터(범위·속도 검사, 거부 사유 기록)
