#!/usr/bin/env bash
set -euo pipefail

if [[ "$#" -gt 0 && "$1" != "--inhibited" ]]; then
    exec systemd-inhibit --what=sleep:idle:handle-lid-switch --mode=block --who=autodrive-cuda \
        --why="Keep the NVIDIA driver available during CUDA work" \
        bash "${BASH_SOURCE[0]}" --inhibited "$@"
fi
if [[ "${1:-}" == "--inhibited" ]]; then
    shift
fi

# Match the system Python used by the ROS Humble executables in this workspace.
/usr/bin/python3 - <<'PY'
import sys

try:
    import torch
    import torchvision

    torch.cuda.init()
    device = torch.device('cuda:0')
    inputs = torch.ones((1, 1, 8, 8), device=device)
    weight = torch.ones((1, 1, 3, 3), device=device)
    if torch.nn.functional.conv2d(inputs, weight)[0, 0, 0, 0].item() != 9:
        raise RuntimeError('Unexpected CUDA convolution result')
    boxes = torch.tensor([[0., 0., 2., 2.]], device=device)
    if torchvision.ops.nms(boxes, torch.ones(1, device=device), .5).item() != 0:
        raise RuntimeError('Unexpected CUDA NMS result')
    torch.cuda.synchronize(device)
    free, total = torch.cuda.mem_get_info(device)
    print(f'CUDA OK · {torch.cuda.get_device_name(device)} · PyTorch {torch.__version__} · '
          f'{free // 2**20}/{total // 2**20} MiB free')
except Exception as exc:
    sys.exit(f'CUDA preflight failed in {sys.executable}: {exc}')
PY

if [[ "$#" -gt 0 ]]; then
    exec "$@"
fi
