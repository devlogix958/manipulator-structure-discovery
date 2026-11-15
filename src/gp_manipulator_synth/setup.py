import os
from glob import glob
from setuptools import find_packages, setup

pkg = 'gp_manipulator_synth'
setup(
    name=pkg,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'launch'), glob('launch/*.py')),
        (os.path.join('share', pkg, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Developer',
    maintainer_email='dev@example.com',
    description='GP synthesis of manipulator structure',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'viewer = gp_manipulator_synth.viewer:main',
        'experiments = gp_manipulator_synth.experiments:main',
    ]},
)
