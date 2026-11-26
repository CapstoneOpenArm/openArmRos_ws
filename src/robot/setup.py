
from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    package_data={
        'robot.rl_package': ['*.xml', 'meshes/*'],
    },
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
        glob(os.path.join('launch', '*launch.py'))), 
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bxnchxchi',
    maintainer_email='benchi2507@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hardware = robot.hardware:main',
            'endeffector = robot.endeffector:main',
            'control = robot.control:main',
            'key = robot.key:main',
            # 'qtod = robot.qtod:main',
            'grasppoint = robot.grasppoint:main',
            'external_force = robot.external_force:main',
        ],
    },
)
