# Shared setup for the fetch demo scripts.
D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
S=$HOME/tennisbot_logs/fetch_demo; mkdir -p $S
cd $D/../../tennisbot_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH=$HOME/.local/tennisbot_py:$PYTHONPATH
