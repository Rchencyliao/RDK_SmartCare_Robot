from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'track_people'

data_files = [
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]

launch_dir = os.path.join(os.path.dirname(__file__), 'launch')
data_files.append(('share/' + package_name + '/launch', glob(os.path.join(launch_dir, '*.launch.py'))))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=[
        'setuptools',
        'rclpy',
        'cv_bridge',
        'sensor_msgs',
        'geometry_msgs',
        'numpy',
        'opencv-python',
        'hbm_runtime'
    ],
    zip_safe=True,
    maintainer='sunrise',
    maintainer_email='sunrise@todo.todo',
    description='Track people with human pose estimation',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'track_people_node = track_people.track_people_node:main'
        ],
    },
)
