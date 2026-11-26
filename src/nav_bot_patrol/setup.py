import os
from glob import glob

from setuptools import setup

package_name = 'nav_bot_patrol'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        # ament 资源索引，缺少这个文件 ros2 run 会找不到包
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch 与参数文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nav_bot_maintainer',
    maintainer_email='student@example.com',
    description='多点巡检与动态障碍物驱动节点',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_node = nav_bot_patrol.patrol_node:main',
            'dynamic_obstacle = nav_bot_patrol.dynamic_obstacle:main',
        ],
    },
)
