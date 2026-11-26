cmake_minimum_required(VERSION 3.8)
project(nav_bot_gazebo)

# 纯资源包：世界文件 + launch
find_package(ament_cmake REQUIRED)

install(DIRECTORY
  worlds
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
