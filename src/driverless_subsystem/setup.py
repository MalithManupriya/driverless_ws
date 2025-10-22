from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'driverless_subsystem'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), 
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@university.com',
    description='Autonomous cone detection and navigation system',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cone_detector = driverless_subsystem.cone_detector:main',
            'midline_planner = driverless_subsystem.midline_planner:main',
            'pure_pursuit_controller = driverless_subsystem.pure_pursuit_controller:main',
        ],
    },
)