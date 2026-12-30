#!/bin/bash
# Runs lidar_drive_ros.py with the car's ROS. "thi.sh ros" starts the car's ROS nodes instead.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source /opt/ros/melodic/setup.bash || exit 1
[ -f ~/catkin_ws/devel/setup.bash ] && source ~/catkin_ws/devel/setup.bash
unset ROS_IP
export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost PYTHONDONTWRITEBYTECODE=1
if [ "$1" = ros ]; then
  exec roslaunch jetracer slam.launch
fi
exec python2.7 -u lidar_drive_ros.py "$@"
