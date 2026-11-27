#!/usr/bin/env bash
# CUDA PyTorch for yolo_detection (chapter 23), in its own directory; delete it to return to the CPU.
set -euo pipefail
ENV_DIR="${HOME}/.cache/xtdrone/gpu"
# sudo drops /usr/lib/wsl/lib (WSL's nvidia-smi) from PATH and would leave root-owned files
[[ ${EUID} -ne 0 ]] || { echo "run without sudo: scripts/install_yolo_gpu.sh" >&2; exit 1; }
command -v nvidia-smi >/dev/null || { echo "no NVIDIA driver (nvidia-smi not found)" >&2; exit 1; }
/usr/bin/python3 -m venv "${ENV_DIR}"
# cu126 builds still support older GPUs such as Pascal (GTX 10xx)
"${ENV_DIR}/bin/pip" install --ignore-installed torch --index-url https://download.pytorch.org/whl/cu126
"${ENV_DIR}/bin/python" -c 'import torch
x = torch.nn.functional.conv2d(torch.zeros(1, 3, 8, 8, device="cuda"), torch.zeros(1, 3, 3, 3, device="cuda"))
print("OK:", torch.__version__, "on", torch.cuda.get_device_name(0))'
