#! /usr/bin/bash
ros2 topic pub -r 10 /offload_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}" --once && ros2 topic pub -r 10 /offload_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0]}" --once
