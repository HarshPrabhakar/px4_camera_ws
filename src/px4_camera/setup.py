from setuptools import setup

setup(
    name='px4_camera', version='0.1.0', packages=['px4_camera'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/px4_camera']),
        ('share/px4_camera', ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['viewer = px4_camera.viewer:main']},
)
