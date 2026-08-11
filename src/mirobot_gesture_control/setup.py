"""Package standalone MediaPipe tests and ROS 2 Mirobot gesture control."""

import os
from glob import glob

from setuptools import setup


package_name = 'mirobot_gesture_control'
project_license = os.path.join('..', '..', 'LICENSE')

share_files = ['package.xml', 'README.md', 'requirements.txt']
if os.path.isfile(project_license):
    share_files.append(project_license)

data_files = [
    (
        'share/ament_index/resource_index/packages',
        ['resource/' + package_name],
    ),
    (
        'share/' + package_name,
        share_files,
    ),
]

for directory, pattern in (
    ('config', 'config/*.yaml'),
    ('launch', 'launch/*.launch.py'),
):
    files = glob(pattern)
    if files:
        data_files.append(
            (os.path.join('share', package_name, directory), files)
        )

model_files = glob('models/*.task') + glob('models/*.md')
if model_files:
    data_files.append(
        (os.path.join('share', package_name, 'models'), model_files)
    )

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=data_files,
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='kjy',
    maintainer_email='love2851030@naver.com',
    description='MediaPipe gesture recognition and safe Mirobot ROS control',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'webcam_test = mirobot_gesture_control.webcam_test:main',
            (
                'mediapipe_gesture_test = '
                'mirobot_gesture_control.mediapipe_gesture_test:main'
            ),
            (
                'gesture_recognizer_node = '
                'mirobot_gesture_control.gesture_recognizer_node:main'
            ),
            (
                'gesture_controller = '
                'mirobot_gesture_control.gesture_controller:main'
            ),
        ],
    },
)
