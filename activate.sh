# Source this file: source /home/generic/projects/Teleoperation/activate.sh
TELEOP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${CONDA_PREFIX-} == "$TELEOP_ROOT/.envs/quest" ]]; then conda deactivate; fi
unset PYTHONPATH
source "$TELEOP_ROOT/.venv/bin/activate"
export TELEOP_ROOT
export PATH="$TELEOP_ROOT/bin:$TELEOP_ROOT/.tools/usr/bin:$TELEOP_ROOT/.tools/sbin:$PATH"
export PIP_CACHE_DIR="$TELEOP_ROOT/.cache/pip"
