from setuptools import setup
import os
from glob import glob

package_name = 'aubo_track_demo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'models'), glob('models/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'plugins'), glob('plugins/*.so')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aw',
    maintainer_email='aw@example.com',
    description='AUBO i16 coarse-fine approach demo',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'target_source = aubo_track_demo.target_source:main',
            'vision_sim = aubo_track_demo.vision_sim:main',
            'approach_controller = aubo_track_demo.approach_controller:main',
            'joint_sweep = aubo_track_demo.joint_sweep:main',
            'ptp_demo = aubo_track_demo.ptp_demo:main',
            'cartesian_ptp = aubo_track_demo.cartesian_ptp:main',
            'servo_demo = aubo_track_demo.servo_demo:main',
            'velocity_servo = aubo_track_demo.velocity_servo:main',
            'pendulum_servo = aubo_track_demo.pendulum_servo:main',
            'swing_driver = aubo_track_demo.swing_driver:main',
            'cube_vision = aubo_track_demo.cube_vision:main',
            'reach_cube = aubo_track_demo.reach_cube:main',
            'swing_vision = aubo_track_demo.swing_vision:main',
            'grading_track = aubo_track_demo.grading_track:main',
        ],
    },
)
