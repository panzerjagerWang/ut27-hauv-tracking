#!/usr/bin/env bash
# Builds ~/ut27_venv: the packages of the OSPREY2 environment with the CUDA build of PyTorch for JetPack 6 (CUDA 12.6,
# Python 3.10). The OSPREY2 environment keeps its CPU build. Afterwards run: control.sh setup
# The two wheels are taken from ~/ut27_models/wheels when they are there (the Jetson downloads them slowly; on 2026-12-23
# the laptop fetched them and copied them over USB), otherwise from the Jetson AI Lab index.
set -uo pipefail
V=${HOME}/ut27_venv; W=${HOME}/osprey2_jetson/wheels; L=${HOME}/ut27_models/wheels
torch=torch-2.8.0-cp310-cp310-linux_aarch64.whl; vision=torchvision-0.23.0-cp310-cp310-linux_aarch64.whl
[[ -x ${V}/bin/python ]] || python3 "${W}/virtualenv.pyz" -q --system-site-packages "${V}" || exit 1
py=${V}/bin/python
"${py}" -m pip install -q --no-index --find-links "${W}" "numpy==1.26.4" "numba==0.61.2" gymnasium opencv-python matplotlib pillow pyyaml requests scipy psutil polars nvidia-ml-py || exit 2
"${py}" -m pip install -q --no-index --find-links "${W}" --no-deps "ultralytics==8.4.158" ultralytics-thop || exit 3
if [[ -f ${L}/${torch} && -f ${L}/${vision} ]]; then
  "${py}" -m pip install -q --index-url https://pypi.tuna.tsinghua.edu.cn/simple "${L}/${torch}" "${L}/${vision}" "numpy==1.26.4" || exit 4
else
  "${py}" -m pip install -q --index-url https://pypi.jetson-ai-lab.io/jp6/cu126 --extra-index-url https://pypi.tuna.tsinghua.edu.cn/simple "torch==2.8.0" "torchvision==0.23.0" "numpy==1.26.4" || exit 4
fi
"${py}" -c 'import numpy, numba, torch, torchvision, ultralytics, gymnasium, cv2, pymavlink, smbus2; print(f"torch {torch.__version__} (CUDA {torch.cuda.is_available()}), torchvision {torchvision.__version__}, ultralytics {ultralytics.__version__}, numpy {numpy.__version__}")'
