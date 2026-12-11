from setuptools import setup

package_name = 'multi_robot_coordination'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='koech',
    maintainer_email='witneykoech@gmail.com',
    description='Decentralized multi-robot area coordination',
    license='Apache-2.0',
    tests_require=['pytest'],
)