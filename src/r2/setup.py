from glob import glob

from setuptools import find_packages, setup

package_name = 'r2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/weights',
            [f for f in glob('weights/*') if not f.endswith(('.md', '.gitkeep'))]),
        ('share/' + package_name, ['gamefield.pcd']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Awab Ismail',
    maintainer_email='awab011@hotmail.com',
    description='Camera-LiDAR fusion for KFS detection and localization (ABU Robocon 2026, R2)',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kfs_camera_node        = r2.kfs_camera_detection:main',
            'kfs_fusion_node        = r2.lidar_camera_fusion:main',
            'r1_localization_node   = r2.r1_localization:main',
            'lidar_preprocess_node  = r2.lidar_preprocessing:main',
            'r2_localization_node   = r2.r2_localization:main',
        ],
    },
)
