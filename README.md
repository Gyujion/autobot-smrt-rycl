# autobot-smrt-rycl
PA_1기 AUTOBOT 재활용쓰레기 분류 프로젝트

## 기본 구조

```text
autobot-smrt-rycl/
├── docs/
├── ros_ws/
│   └── src/
│       ├── bringup/
│       ├── description/
│       ├── interfaces/
│       ├── hardware/
│       ├── perception/
│       ├── navigation/
│       ├── manipulation/
│       └── mission/
├── README.md
└── .gitignore
```

- `docs/`: 아키텍처 및 설계 문서
- `bringup/`: PC·RPi 실행 구성
- `description/`: 로봇 모델·URDF·TF
- `interfaces/`: 공통 메시지·서비스·액션
- `hardware/`: 센서 및 구동기 연결
- `perception/`: 물체 위치 추정 및 분류
- `navigation/`: 지도·위치 추정·주행
- `manipulation/`: 집기·그리퍼·배출
- `mission/`: 미션 상태머신 및 전체 작업 흐름

현재는 폴더 골격만 구성되어 있으며, ROS 2 패키지 정의와 실행 코드는 추후 추가합니다.
