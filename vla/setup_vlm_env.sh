#!/usr/bin/env bash
# VLM 전용 venv (handoff 12/1 결정: VLM은 SmolVLA와 venv 분리)
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:$PATH"
uv venv --python 3.12 .venv_vlm
source .venv_vlm/bin/activate
uv pip install --torch-backend cu128 torch torchvision "transformers>=5.2" accelerate pillow numpy num2words
uv pip freeze > requirements_vlm.lock.txt
python -c "import torch;assert 'sm_120' in torch.cuda.get_arch_list();print('VLM venv OK', torch.__version__)"
hf download HuggingFaceTB/SmolVLM2-500M-Video-Instruct
