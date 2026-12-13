#!/bin/bash
# Build a fresh directory. Existing Ubuntu workstation already has this environment.
set -eo pipefail
cd "$(dirname "$0")"
base=${BASE_IMAGE:-gitlab-registry.oit.duke.edu/introtorobotics/mems-robotics-toolkit@sha256:bda57e13308c372201919b2ff4275f4ae7fc58d29385fdc3e5a281798d34f989}
mkdir -p logs ros/src
if [[ ! -e px4 ]]; then
 git clone --depth 1 -b v1.16.2 https://github.com/PX4/PX4-Autopilot.git px4
fi
git -C px4 submodule update --init --recursive --depth 1 --jobs 5 Tools/simulation/gz src/drivers/gps/devices src/modules/mavlink/mavlink src/lib/events/libevents src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client src/lib/heatshrink/heatshrink src/lib/crypto/monocypher src/lib/cdrstream
if [[ ! -e ros/src/px4_msgs ]]; then
 git clone -b release/1.16 https://github.com/PX4/px4_msgs.git ros/src/px4_msgs
 git -C ros/src/px4_msgs checkout 392e831c1f659429ca83902e66820d7094591410
fi
test -e agent || git clone --depth 1 -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git agent
docker build --build-arg "BASE_IMAGE=$base" -t pnc-x500:tools - < Dockerfile
id=$(docker run -d -v "$PWD:/lab" -w /lab --entrypoint sleep pnc-x500:tools infinity)
trap 'docker stop -t 2 "$id" >/dev/null' EXIT
docker exec "$id" bash -ec '
 git config --global --add safe.directory /lab/px4
 git config --global --add safe.directory /lab/px4/src/modules/mavlink/mavlink
 (cd px4; make -j9 px4_sitl_default; cmake --build build/px4_sitl_default --target px4_gz_plugins -j4)
 (source /opt/ros/jazzy/setup.bash; cd ros; MAKEFLAGS=-j6 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release)
 cmake -S agent -B agent/build -DUAGENT_BUILD_EXECUTABLE=ON -DUAGENT_USE_SYSTEM_FASTDDS=OFF
 cmake --build agent/build -j6
 cmake --install agent/build
 ldconfig'
docker commit "$id" pnc-x500:runtime
bash compile.sh
