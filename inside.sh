#!/bin/bash
set -eo pipefail
cd /lab
export X500_SIM_ONLY=1 GZ_IP=127.0.0.1 GZ_PARTITION=ros_x500 HEADLESS=1 PX4_SIM_MODEL=gz_x500
export ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PX4_GZ_WORLD="$1"
if [ "${X500_GZ_TIME:-0}" = 1 ]; then
  export PX4_PARAM_UXRCE_DDS_SYNCT=0
fi
B=/lab/px4/build/px4_sitl_default
D=/lab/runs/$3/$1_$2
mkdir -p "$D/rootfs"
D=$(realpath "$D")
sed -e 's@^export PX4_GZ_WORLDS=.*@export PX4_GZ_WORLDS=/lab/out@' -e 's@^export GZ_SIM_SERVER_CONFIG_PATH=.*@export GZ_SIM_SERVER_CONFIG_PATH=/lab/out/server.config@' "$B/rootfs/gz_env.sh" > "$D/rootfs/gz_env.sh"
sed '/libGstCameraSystem/d' /lab/px4/src/modules/simulation/gz_bridge/server.config > "$D/server.config"
sed -i "s@/lab/out/server.config@$D/server.config@" "$D/rootfs/gz_env.sh"
MicroXRCEAgent udp4 -p 8888 >"$D/agent.log" 2>&1 &
agent=$!
python3 /lab/gcs.py >"$D/gcs.log" 2>&1 &
gcs=$!
cd "$D/rootfs"
"$B/bin/px4" -d "$B/etc" > "$D/px4.log" 2>&1 &
px=$!
cd /lab
source /opt/ros/jazzy/setup.bash
source /lab/ros/install/setup.bash
unset ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
status=0
python3 -u fly.py "$1" "$2" "$D" >"$D/flight.log" 2>&1 || status=$?
cat "$D/flight.log"
"$B/bin/px4-shutdown" >/dev/null 2>&1 || true
sleep 1
exit "$status"
