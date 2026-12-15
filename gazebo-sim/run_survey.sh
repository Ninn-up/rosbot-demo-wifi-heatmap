#!/bin/bash
set -e

echo "Iniciando varredura autônoma de Wi-Fi RSSI no Gazebo..."
docker exec -it -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp limo-gazebo-sim bash -c "
  source /opt/ros/foxy/setup.bash &&
  source /ros2_ws/install/setup.bash &&
  ros2 launch limo_wifi_heatmap wifi_heatmap.launch.py \
    map_yaml:=/ros2_ws/install/limo_gazebo_sim/share/limo_gazebo_sim/maps/test_arena.yaml \
    output_dir:=/root/heatmaps \
    density:=26 \
    collision_range:=8 \
    num_measurements:=5 \
    measurement_interval:=0.2 \
    goal_timeout:=90.0 \
    use_sim_time:=true \
    simulate_rssi:=true \
    ap_x:=2.4 \
    ap_y:=-1.8 \
    show_gui:=false
"
