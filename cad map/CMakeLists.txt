cmake_minimum_required(VERSION 3.8)
project(lane_map_ros2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY maps launch
  DESTINATION share/${PROJECT_NAME})

# 预览图也装进 share，方便现场查看（不影响导航）
install(DIRECTORY preview
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

# 转换 / 预览脚本：ros2 run lane_map_ros2 dxf_to_ros2_map.py
install(PROGRAMS
  scripts/dxf_to_ros2_map.py
  scripts/make_previews.py
  scripts/check_map_msg.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES README.md
  DESTINATION share/${PROJECT_NAME})

ament_package()