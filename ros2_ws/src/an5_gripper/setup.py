from setuptools import setup

package_name = 'an5_gripper'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/gripper_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AN5 - Unicauca',
    maintainer_email='360355132+afbuitron@users.noreply.github.com',
    description='Pinza Hitbot del AN5 en ROS 2',
    license='BSD-3-Clause',
    entry_points={'console_scripts': ['gripper_node = an5_gripper.gripper_node:main']},
)
