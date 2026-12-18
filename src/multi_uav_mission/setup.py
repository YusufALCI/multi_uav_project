from setuptools import find_packages, setup

package_name = 'multi_uav_mission'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yusuf',
    maintainer_email='1030521298@erciyes.edu.tr',
    description='Extensible mission lifecycle and multi-waypoint management for MultiUAV.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mission_manager = multi_uav_mission.mission_manager:main',
        ],
    },
)
