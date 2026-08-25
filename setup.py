from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'mv_launch'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/mv_launch']),
        ('share/mv_launch', ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='moreno',
    maintainer_email='moreno.waelchli@aris-space.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'flange_pose_publisher = mv_launch.flange_pose_publisher:main',
        ],
    },
)
