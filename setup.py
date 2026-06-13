from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'sparki_gaze'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*.task') + glob('models/*.tflite')),  # tflite kept for future use
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Adam Austin',
    maintainer_email='adam@novitasventures.com',
    description='Webcam gaze and head-pose control for the ArcBotics Sparki robot.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'capture_node = sparki_gaze.capture_node:main',
            'iris_node = sparki_gaze.iris_node:main',
            'servo_node = sparki_gaze.servo_node:main',
            'intent_node = sparki_gaze.intent_node:main',
            'planner_node = sparki_gaze.planner_node:main',
            'sparki_bridge_node = sparki_gaze.sparki_bridge_node:main',
            'dashboard_node = sparki_gaze.dashboard_node:main',
        ],
    },
)
