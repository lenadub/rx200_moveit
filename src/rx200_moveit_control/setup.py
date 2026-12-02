from setuptools import find_packages, setup

package_name = 'rx200_moveit_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='master26',
    maintainer_email='master26@todo.todo',
    description='ROS 2 MoveIt Action Client for the Interbotix RX200 robotic arm',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',        ],
    },        
    
    entry_points={
        'console_scripts': [
            'cube_localization = rx200_moveit_control.cube_localization:main',
            'action_client = rx200_moveit_control.action_client:main',
            "input_manager_node = rx200_moveit_control.input_manager_node:main",
            'rx200_gui = rx200_moveit_control.main_window:main',
            'cube_localization = rx200_moveit_control.cube_localization:main',
        ],
    },
)
