from glob import glob
from setuptools import setup

package_name = 'turtlebot3_nav_demo'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hassaan Imran',
    maintainer_email='i.hassaan722@gmail.com',
    description='ROS 2 TurtleBot3 obstacle avoidance, LiDAR inspection and goal navigation demos',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'obstacle_avoider = turtlebot3_nav_demo.obstacle_avoider:main',
            'scan_inspector = turtlebot3_nav_demo.scan_inspector:main',
            'goal_navigator = turtlebot3_nav_demo.goal_navigator:main',
        ],
    },
)
