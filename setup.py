from setuptools import setup
import os
from glob import glob

package_name = 'ackermann_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'docs'), glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SeSAC Robot Team',
    maintainer_email='sesac@robot.com',
    description='Hybrid PID+MPC controller for Ackermann steering robots',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'velocity_smoother = ackermann_controller.velocity_smoother:main',
            'ackermann_mpc = ackermann_controller.ackermann_mpc:main',
            'twist_stabilizer = ackermann_controller.twist_stabilizer:main',
        ],
    },
)
