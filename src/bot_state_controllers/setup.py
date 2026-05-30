from setuptools import find_packages, setup

package_name = 'bot_state_controllers'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maninder',
    maintainer_email='maninderjha05@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_state_publisher = bot_state_controllers.robot_state_publisher:main',
            'simple_speed_controller = bot_state_controllers.simple_speed_controller:main',
            'noisy_controller = bot_state_controllers.noisy_controller:main',
        ],
    },
)
