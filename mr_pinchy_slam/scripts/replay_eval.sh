#!/usr/bin/env bash
# Replay a bag through the odometry (default) or the full SLAM stack, record the
# result, and score it against mocap.
#   scripts/replay_eval.sh <bag_dir> [out_dir] [rate]
#   MODE=slam scripts/replay_eval.sh <bag_dir>          # also plays the sonar, runs RTAB-Map
#   EKF_CONFIG=/path/ekf.yaml scripts/replay_eval.sh <bag_dir>
# Uses ROS_DOMAIN_ID=77 so the live machine (mavros/mocap on domain 0) is not disturbed.
set -eo pipefail   # no -u: ROS setup.bash uses unset variables
BAG=$(realpath "$1")
OUT=${2:-/tmp/mr_pinchy_slam_eval}
RATE=${3:-2.0}
MODE=${MODE:-odom}
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../../.." && pwd)   # underwater_ws

export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
rm -rf "$OUT" "$OUT.db"

PLAY_TOPICS=(/nucleus_node/ahrs_packets /dvl/velocity /dvl/imu /mocap/mr_pinchy/pose)
RECORD_TOPICS=(/odometry/filtered /mocap/mr_pinchy/pose)
if [ "$MODE" = slam ]; then
    LAUNCH=(slam.launch.py rviz:=false legacy_sonar_frame:=true database_path:="$OUT.db")
    PLAY_TOPICS+=(/sonar_node/point_cloud)
    RECORD_TOPICS+=(/rtabmap/localization_pose /rtabmap/mapPath /rtabmap/info)
else
    LAUNCH=(odom.launch.py legacy_sonar_frame:=true)
fi

stop() {  # SIGTERM (background jobs ignore SIGINT); rtabmap saves its database on it. Then escalate.
    kill -TERM "$1" 2>/dev/null || return 0
    for _ in $(seq 40); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
    pkill -KILL -P "$1" 2>/dev/null; kill -KILL "$1" 2>/dev/null || true
}

ros2 launch mr_pinchy_slam "${LAUNCH[@]}" use_sim_time:=true ${EKF_CONFIG:+ekf_config:=$EKF_CONFIG} \
    >"$OUT.launch.log" 2>&1 &
LAUNCH_PID=$!
sleep 4
ros2 bag record -o "$OUT" "${RECORD_TOPICS[@]}" >"$OUT.record.log" 2>&1 &
RECORD_PID=$!
sleep 2
ros2 bag play "$BAG" --clock --rate "$RATE" --topics "${PLAY_TOPICS[@]}" >"$OUT.play.log" 2>&1
sleep 3
stop $RECORD_PID
stop $LAUNCH_PID

EVAL="$HERE/../mr_pinchy_slam/eval_odom_vs_mocap.py"
python3 "$EVAL" "$OUT"
if [ "$MODE" = slam ]; then
    echo; echo "===== RTAB-Map localization_pose (map frame) vs mocap ====="
    python3 "$EVAL" "$OUT" --odom-topic /rtabmap/localization_pose
fi
