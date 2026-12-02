#!/usr/bin/env bash
# 할 일 B·C: SmolVLA 학습/추론 환경 설치 (노트북: Ubuntu 24.04, RTX 5060 Laptop 8GB, 드라이버 595)
# 사용법: bash setup_env.sh   (작업 폴더: 이 스크립트가 있는 폴더, 예: ~/git/team_project)
set -euo pipefail

WORK="$(cd "$(dirname "$0")" && pwd)"   # 스크립트가 있는 폴더 = 작업 폴더
LEROBOT_VER=0.7.0          # 11/30 기준 PyPI 최신. 팀 전체가 같은 버전 사용
TORCH_BACKEND=cu128        # Blackwell(sm_120) 최소 요구. 실패 시 cu130(드라이버 580+ 지원)으로 변경

# 1) 시스템 패키지 (TorchCodec은 PyTorch>=2.10에서 시스템 ffmpeg 사용 가능)
sudo apt-get update
sudo apt-get install -y git ffmpeg build-essential pkg-config python3-dev

# 2) uv 설치
command -v uv >/dev/null || curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"

# 3) venv (Python 3.12) — ROS 2 Python과 섞이지 않게 ROS setup.bash를 source하지 않은 셸에서 실행
mkdir -p "$WORK" && cd "$WORK"
uv venv --python 3.12 .venv
source .venv/bin/activate

# 4) PyTorch(cu128) + LeRobot SmolVLA (+peft: LoRA 대비)
uv pip install --torch-backend "$TORCH_BACKEND" "lerobot[smolvla,training,peft]==${LEROBOT_VER}"

# 5) 버전 고정 기록 (실험 기록용)
uv pip freeze > requirements.lock.txt

# 6) GPU 확인
python - <<'PY'
import torch, platform, importlib.metadata as m
print({"python": platform.python_version(), "lerobot": m.version("lerobot"),
       "torch": torch.__version__, "cuda_build": torch.version.cuda,
       "cuda_ok": torch.cuda.is_available()})
arch = torch.cuda.get_arch_list()
print("arch_list:", arch)
assert torch.cuda.is_available(), "CUDA 사용 불가"
assert "sm_120" in arch, "sm_120 없음 → TORCH_BACKEND=cu130 으로 재설치"
print("GPU:", torch.cuda.get_device_name(0))
x = torch.randn(1024, 1024, device="cuda"); print("matmul OK:", (x @ x).sum().item() != 0)
PY

# 7) 할 일 C: 체크포인트 미리 받기 (HF 로그인은 토큰을 화면/로그에 남기지 않도록 대화형으로)
#    hf auth login   ← 필요할 때 직접 실행 (공개 모델만 받으면 생략 가능)
hf download lerobot/smolvla_base
hf download HuggingFaceTB/SmolVLM2-500M-Video-Instruct   # SmolVLA 백본(토크나이저·설정)
hf download Harrysunshine/so101-smolvla-real-9task || echo "[경고] 9task 다운로드 실패(삭제됐을 수 있음)"

echo "설치 완료. 다음: python smoke_smolvla.py"
