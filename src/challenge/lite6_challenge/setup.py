import os
from glob import glob

from setuptools import find_packages, setup


package_name = 'lite6_challenge'


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Baldaia-Lavos',
    maintainer_email='grupo@example.com',
    description='Integração do Lite 6 para jogar o jogo do galo.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'play = lite6_challenge.challenge_node:main',
            'check_board = lite6_challenge.board:main',
            'touch = lite6_challenge.touch:main',
            'analyze = lite6_challenge.analyze:main',
        ],
    },
)
