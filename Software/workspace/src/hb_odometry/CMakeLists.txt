# Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
# This source code is the intellectual property of e-Yantra, IIT Bombay,
# provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
# Sharing or redistribution of this material, in whole or in part, is not permitted.

cmake_minimum_required(VERSION 3.8)
project(hb_odometry)

find_package(ament_cmake REQUIRED)

# The node is a plain rclpy script; ament_cmake installs it executable so
# `ros2 run hb_odometry holonomic_perception.py` finds it.
install(PROGRAMS
  src/holonomic_perception.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
