from setuptools import setup
import os
from glob import glob

package_name = 'dagger_sim'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # models 폴더는 GZ_SIM_RESOURCE_PATH로 소스 경로를 직접 잡을 거라 별도 install 불필요
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='DAgger data collection package',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_teleop_node = dagger_sim.sim_teleop_node:main',
            'aruco_localizer_node = dagger_sim.aruco_localizer_node:main',
            'goal_vector_node = dagger_sim.goal_vector_node:main',
            'policy_inference_node = dagger_sim.policy_inference_node:main',
            'episode_manager_node = dagger_sim.episode_manager_node:main',
            'joystick_bridge_node = dagger_sim.joystick_bridge_node:main',
            'keyboard_teleop_node = dagger_sim.keyboard_teleop_node:main',
        ],
    },
)