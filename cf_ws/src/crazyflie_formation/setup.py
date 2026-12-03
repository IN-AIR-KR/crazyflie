from glob import glob

from setuptools import find_packages, setup

package_name = 'crazyflie_formation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'PyYAML', 'osqp>=1.0,<2'],
    zip_safe=True,
    description='Crazyflie formation flight with distributed MPC and motion-capture tracked dynamic obstacles.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'formation = crazyflie_formation.node:main',
        'fake_wand = crazyflie_formation.fake_wand:main',
        'offline_sim = crazyflie_formation.offline_sim:main',
    ]},
)
