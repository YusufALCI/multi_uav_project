from setuptools import find_packages, setup

package_name = 'multi_uav_swarm'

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
    description='Plugin-friendly swarm coordination and formation algorithms for MultiUAV.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'swarm_node = multi_uav_swarm.swarm_node:main',
        ],
    },
)
