#!/bin/bash
### 防重复启动：上一套 bringup 没退干净时再跑本脚本，第二套会向同一个 master
### 注册同名节点，第一套全部收到 "new node registered with same name" 被顶掉，
### 里程计与融合位姿随之断流（现场表现就是 /odom_valid=False 不停刷）。这里直接拦住。
source /opt/ros/melodic/setup.bash 2>/dev/null
if rosnode list 2>/dev/null | grep -qE '^/abot_driver$'; then
  echo "[abot] 检测到 /abot_driver 已在运行：请先关闭上一套 bringup/导航再启动本脚本"
  exit 1
fi

### 全自动比赛流程（当前启用）：
### 前进0.3m -> 逆时针+90度 -> 后退0.2m -> 识别 -> 播报 -> 三个点位打靶 -> 终点播报 ###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 4;  source ~/781030/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 10; source ~/781030/devel/setup.bash; roslaunch robot_slam navigation.launch sideways:=false; exec bash"' \
--tab -e 'bash -c "sleep 13; source ~/781030/devel/setup.bash; roslaunch track_tag usb_cam_with_calibration.launch; exec bash"' \
--tab -e 'bash -c "sleep 14; source ~/781030/devel/setup.bash; rosrun abot_vlm identify_service.py _auto_once:=false _voice_enable:=false; exec bash"' \
--tab -e 'bash -c "sleep 16; source ~/781030/devel/setup.bash; roslaunch track_tag ar_track_camera.launch; exec bash"' \
--tab -e 'bash -c "sleep 19; source ~/781030/devel/setup.bash; roslaunch find_object_2d find_object_2d.launch; exec bash"' \
--tab -e 'bash -c "sleep 22; source ~/781030/devel/setup.bash; roslaunch robot_voice tts_subscribe.launch; exec bash"' \
--tab -e 'bash -c "sleep 24; source ~/781030/devel/setup.bash; roslaunch robot_slam multi_goal.launch sideways:=false; exec bash"'


