from glob import glob

from setuptools import find_packages, setup

package_name = 'multi_uav_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/launch',
            glob('launch/*.launch.py'),
        ),
        (
            'share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.parm'),
        ),
        (
            'share/' + package_name + '/templates/world',
            glob('templates/world/*.sdf'),
        ),
        (
            'share/' + package_name + '/templates/models',
            glob('templates/models/*.sdf'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yusuf',
    maintainer_email='1030521298@erciyes.edu.tr',
    description='Multi-UAV ArduPilot SITL and Gazebo simulation bringup.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [],
    },
)
