                                                                                                      
#!/bin/bash
sleep 3
source /home/nvidia/.bashrc
# source /opt/ros/noetic/setup.bash
# export LD_LIBRARY_PATH=/opt/ros/noetic/lib:$LD_LIBRARY_PATH

# SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# base directory
dir_receive="/home/nvidia/smolVLA"
dir_inference="/home/nvidia/smolVLA/lerobot/src"


# sleep 2
# # Start ACT nodes
# gnome-terminal --window --working-directory=${ACT_DIR} --title='ACT' -e 'bash -c "source devel/setup.bash;roslaunch action_data_fusion action_data_fusion.launch;exec bash;"' \


sleep 2
# DataCapture nodes: save data
gnome-terminal --working-directory=${dir_receive} --title='Data_receive' -e "bash -ic \"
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
# conda init
sleep 5
conda activate base
sleep 3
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
gnome-terminal --working-directory=${dir_inference} --title='smolvla' -e "bash -ic \"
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
# conda init
sleep 5
conda activate base
sleep 3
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


# sleep 3

# exit 0
