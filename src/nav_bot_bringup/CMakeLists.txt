cmake_minimum_required(VERSION 3.8)
project(nav_bot_bringup)

# 纯资源包：launch / 参数 / 地图 / 行为树 / rviz 配置
find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  maps
  behavior_trees
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
