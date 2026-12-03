from setuptools import find_packages, setup

package_name = 'lite6_vel_tools'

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
    maintainer='cazevedo',
    maintainer_email='cazevedo@ipn.pt',
    description='LW3 Part C: measurement tool for the Lite 6 velocity control (Robotics 02000537).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'measure = lite6_vel_tools.measure:main',
            'ik_follow = lite6_vel_tools.ik_follow:main',
        ],
    },
)
