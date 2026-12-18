# Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
# This source code is the intellectual property of e-Yantra, IIT Bombay,
# provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
# Sharing or redistribution of this material, in whole or in part, is not permitted.

cmake_minimum_required(VERSION 3.8)
project(hb_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Pose2D.msg"
  "msg/Poses2D.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
