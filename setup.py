from setuptools import setup

package_name = 'adnr2_kinect'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ADN ROBOTICS FR',
    maintainer_email='adnroboticsfr@gmail.com',
    description='ROS2 Foxy driver for Xbox 360 Kinect via libfreenect',
    license='MIT',
    entry_points={
        'console_scripts': [
            'kinect_node = adnr2_kinect.kinect_node:main',
        ],
    },
)
