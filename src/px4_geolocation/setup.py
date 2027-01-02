from setuptools import setup

setup(
    name='px4_geolocation', version='0.1.0', packages=['px4_geolocation'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/px4_geolocation']),
        ('share/px4_geolocation', ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'register_depth = px4_geolocation.registration_node:main',
        'localize_objects = px4_geolocation.localization_node:main',
        'drone_pose = px4_geolocation.pose_node:main',
        'world_objects = px4_geolocation.world_node:main',
        'geographic_objects = px4_geolocation.geographic_node:main',
        'validate_objects = px4_geolocation.validation_node:main',
    ]},
)
