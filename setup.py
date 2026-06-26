import glob
import os

from setuptools import setup

package_name = 'swerve_plant'

setup(
    name=package_name,
    version='0.1.0',
    py_modules=['joint_plant_node', 'web_server'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob.glob('config/*.yaml')),
        (os.path.join('share', package_name, 'web'), glob.glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robowalker',
    maintainer_email='robot@example.com',
    description='JointState echo plant and web visualization for swerve simulation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'joint_plant_node = joint_plant_node:main',
            'plant_web_server = web_server:main',
        ],
    },
)
