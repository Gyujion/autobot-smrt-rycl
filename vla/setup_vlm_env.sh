#!/usr/bin/env bash
# VLM 전용 venv (handoff 12/1 결정: VLM은 SmolVLA와 venv 분리)
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:$PATH"
uv venv --python 3.12 .venv_vlm
source .venv_vlm/bin/activate
uv pip install --torch-backend cu128 torch==2.11.0 torchvision==0.26.0 transformers==5.24.1 accelerate==1.16.0 peft==0.22.0 pillow numpy num2words   # 정수용 검증 버전 고정(peft: vlm_worker --adapter, 12-09 김혜민)
uv pip freeze > requirements_vlm.lock.local.txt   # 내 PC 설치 결과(원본 lock은 덮어쓰지 않음)
# 카메라 직결 시험(vlm_check_d435.py)용. 실패해도 오프라인 도구는 동작
uv pip install pyrealsense2 opencv-python || echo "[경고] pyrealsense2/opencv 설치 실패: vlm_check_d435.py만 못 씀"
python -c "import torch;ok=torch.cuda.is_available();print('VLM venv OK', torch.__version__, 'cuda', ok, torch.cuda.get_device_name(0) if ok else '-', torch.cuda.get_arch_list() if ok else '')"
hf download HuggingFaceTB/SmolVLM2-500M-Video-Instruct
