                                                                                                      
#!/bin/bash
sleep 5
source /home/nvidia/.bashrc
# source /opt/ros/noetic/setup.bash
# export LD_LIBRARY_PATH=/opt/ros/noetic/lib:$LD_LIBRARY_PATH

# SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# base directory
dir_receive="/home/nvidia/smolVLA"
dir_inference="/home/nvidia/smolVLA/lerobot/src"

# # DPC directory
# dir_imu=$dir_base"/catkin_ws/"
# dir_dpc=$dir_base"/DPC/DPC_test/dpc_exe/"

# # Sensor_Perception directory
# dir_sensor=$dir_base"/Sensor/sensor_release/"
# BAG_DIR=$dir_base"/Sensor/data/bag"

# # Soft directory
# dir_soft=$dir_base"/Soft/soft_release" 
# dir_soft_joystick=$dir_soft"/orin_joystick"
# dir_soft_intel=$dir_soft"/intel_panel"
# dir_soft_gui=$dir_soft"/gui"
# dir_soft_truck=$dir_soft"/truck"

# # ACT directory
# ACT_DIR="/home/nvidia/exca200_action_fused/"


# sleep 10

# # Start roscore
# gnome-terminal --window --working-directory=${dir_ros} --title='roscore' -e 'bash -c "sleep 3;source /opt/ros/noetic/setup.bash;roscore; exec bash;"' \


# sleep 5


# # Start DPC nodes
# gnome-terminal --window --working-directory=${dir_dpc} --title='control' -e 'bash -c "./'${control_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='decision_system' -e 'bash -c "./'${decision_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='gp' -e 'bash -c "./'${gp_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='dp' -e 'bash -c "./'${dp_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='dp_online' -e 'bash -c "./'${dp_online_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='ut' -e 'bash -c "./'${ut_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='ut_online' -e 'bash -c "./'${ut_online_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='rs' -e 'bash -c "./'${rs_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='rs_online' -e 'bash -c "./'${rs_online_node}';exec bash;"' \
# --tab \
# --working-directory=${dir_dpc} --title='traj_integrate' -e 'bash -c "./'${traj_integrate_node}';exec bash;"' \
# # --tab \
# # --working-directory=${dir_soft_joystick} --title='plotjuggler' -e 'bash -c "sleep 5; rosrun plotjuggler plotjuggler;exec bash;"' \



# sleep 2
# # Start ACT nodes
# gnome-terminal --window --working-directory=${ACT_DIR} --title='ACT' -e 'bash -c "source devel/setup.bash;roslaunch action_data_fusion action_data_fusion.launch;exec bash;"' \


sleep 2
# DataCapture nodes: save data
gnome-terminal --working-directory=${dir_receive} --title='Data_receive' -e "bash -c \"
cleanup() {
    printf \\\"\\n>>> Ctrl+C detected. Shutting down...\\\\n\\\" 
    if [ -n \\\"\$ROSBAG_PID\\\" ]; then
        printf \\\">>> Finalizing bag file (PID: \$ROSBAG_PID)...\\\\n\\\"
        kill -SIGINT \$ROSBAG_PID
        wait \$ROSBAG_PID 2>/dev/null
    fi
    printf \\\">>> Shutting down all remaining processes...\\\\n\\\"
    kill 0
}
trap cleanup EXIT
sleep 2
source ~/.bashrc
# source devel/setup.bash
conda activate lerobot
sleep 2
python ubuntu2204_receive_data.py &
# echo \\\">>> Ensuring bag directory exists at ${BAG_DIR}...\\\"
# mkdir -p ${BAG_DIR}
# echo \\\">>> Starting rosbag record in ${BAG_DIR} and Python scripts...\\\"
# ROSBAG_PID=\$!
echo \\\"\\n>>> All processes are running. Press Ctrl+C in this terminal to stop capturing data.\\\"
wait
\""


sleep 2
# DataCapture nodes: save data
gnome-terminal --working-directory=${dir_inference} --title='smolvla' -e "bash -c \"
cleanup() {
    printf \\\"\\n>>> Ctrl+C detected. Shutting down...\\\\n\\\" 
    if [ -n \\\"\$ROSBAG_PID\\\" ]; then
        printf \\\">>> Finalizing bag file (PID: \$ROSBAG_PID)...\\\\n\\\"
        kill -SIGINT \$ROSBAG_PID
        wait \$ROSBAG_PID 2>/dev/null
    fi
    printf \\\">>> Shutting down all remaining processes...\\\\n\\\"
    kill 0
}
trap cleanup EXIT
sleep 2
source ~/.bashrc
# source devel/setup.bash
conda activate lerobot
sleep 2
python lerobot/scripts/lerobot_eval_realtime_smolVLA_redis.py &
# echo \\\">>> Ensuring bag directory exists at ${BAG_DIR}...\\\"
# mkdir -p ${BAG_DIR}
# echo \\\">>> Starting rosbag record in ${BAG_DIR} and Python scripts...\\\"
# ROSBAG_PID=\$!
echo \\\"\\n>>> All processes are running. Press Ctrl+C in this terminal to stop capturing data.\\\"
wait
\""


sleep 3

# exit 0
