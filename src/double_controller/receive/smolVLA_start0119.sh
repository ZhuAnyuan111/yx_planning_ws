                                                                                                      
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
sleep 2
source ~/.bashrc
# source devel/setup.bash
# conda init
sleep 5
conda activate base
sleep 3
conda activate lerobot
sleep 2
python ubuntu2204_receive_data.py 
echo 
echo '>>> Data_receive 进程已退出，请查看上面的错误信息（如果有）。'
echo '>>> 按回车键关闭此窗口...'
read
\""


sleep 2
# DataCapture nodes: save data
gnome-terminal --working-directory=${dir_inference} --title='smolvla' -e "bash -ic \"
sleep 2
source ~/.bashrc
# source devel/setup.bash
# conda init
sleep 5
conda activate base
sleep 3
conda activate lerobot
sleep 2
python lerobot/scripts/lerobot_eval_realtime_smolVLA_redis.py 
echo
echo '>>> smolVLA 推理进程已退出，请查看上面的错误信息（如果有）。'
echo '>>> 按回车键关闭此窗口...'
read
\""


# sleep 3

# exit 0
