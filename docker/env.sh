source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_DATABASE_URI=""   # every model is local; don't stall on the online database
if [ -f /followmap_ws/install/setup.bash ]; then source /followmap_ws/install/setup.bash; fi
