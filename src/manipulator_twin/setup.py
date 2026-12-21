import os
from glob import glob

from setuptools import setup

package_name = 'manipulator_twin'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.gui'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MuhammadAlfarrel',
    maintainer_email='createstudent1988@gmail.com',
    description='Digital twin Manipulator Pro dan GUI Forward/Inverse Kinematics.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'twin_bridge = manipulator_twin.twin_bridge:main',
            'twin_gui = manipulator_twin.gui.main_window:main',
        ],
    },
)
