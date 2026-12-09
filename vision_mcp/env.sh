# Source this before working on the project:  source env.sh
# Keeps every download and cache inside the project folder so wipe.sh can remove it.
export K2_ROOT="${${(%):-%x}:A:h}"
export FREENECT2_PREFIX="$K2_ROOT/.deps/freenect2"
export UV_CACHE_DIR="$K2_ROOT/.cache/uv"
export UV_PROJECT_ENVIRONMENT="$K2_ROOT/.venv"
export UV_PYTHON_DOWNLOADS=never          # reuse an interpreter that is already installed
export YOLO_CONFIG_DIR="$K2_ROOT/.cache/ultralytics"
export TORCH_HOME="$K2_ROOT/.cache/torch"
export HF_HOME="$K2_ROOT/.cache/huggingface"
export MPLCONFIGDIR="$K2_ROOT/.cache/matplotlib"
export XDG_CACHE_HOME="$K2_ROOT/.cache"
