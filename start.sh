#!/bin/bash

source ./install/setup.bash
ros2 topic pub -1 /START std_msgs/msg/Bool "{data: true}"