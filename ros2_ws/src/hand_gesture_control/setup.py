from setuptools import find_packages, setup

package_name = 'hand_gesture_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aksh',
    maintainer_email='abhishek.jain203@gmail.com',
    description='Palm open/closed detection driving the stepper position controller',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gesture_node = hand_gesture_control.gesture_node:main',
            'gesture_to_angle = hand_gesture_control.gesture_to_angle_node:main',
        ],
    },
)
