cmake_minimum_required(VERSION 3.8)
project(nav_bot_description)

# 纯资源包（URDF、launch、rviz 配置），不需要编译任何源码，
# 只需要把目录安装到 share/nav_bot_description 下供其他包通过
# ament_index 的 get_package_share_directory() 找到。
find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
