from setuptools import find_packages, setup

package_name = 'playground_gait'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Datum',
    maintainer_email='dev@datum.local',
    description='ROS 2 rclpy gait node',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gait_node = playground_gait.gait_node:main',
        ],
    },
)
