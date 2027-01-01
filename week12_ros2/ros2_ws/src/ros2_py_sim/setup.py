from glob import glob

from setuptools import find_packages, setup

package_name = 'ros2_py_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    package_data={'': ['py.typed'], 'ros2_py_sim': ['single_leg.xml']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='luoyi-lab',
    maintainer_email='ly20030714@126.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mpc_node = ros2_py_sim.mpc_node:main',
            'sim_node = ros2_py_sim.sim_node:main',
        ],
    },
)
