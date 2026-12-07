# Source this file to enter the isolated ROS/Quest environment.
TELEOP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if declare -F deactivate >/dev/null; then deactivate; fi
source /home/generic/miniconda3/etc/profile.d/conda.sh
conda activate "$TELEOP_ROOT/.envs/quest"
export TELEOP_ROOT
export PYTHONNOUSERSITE=1
export PIP_CACHE_DIR="$TELEOP_ROOT/.cache/pip"
export ROS_DOMAIN_ID=61
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$TELEOP_ROOT/reports/ros_logs"
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export PATH="$TELEOP_ROOT/bin:$TELEOP_ROOT/.tools/usr/bin:$TELEOP_ROOT/.tools/sbin:$PATH"
if [[ -f "$TELEOP_ROOT/QuestArmTeleop/install/setup.bash" ]]; then
  source "$TELEOP_ROOT/QuestArmTeleop/install/setup.bash"
fi
