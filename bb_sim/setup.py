from glob import glob

from setuptools import find_packages, setup

package_name = 'bb_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/homes', glob('homes/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='unbiddenautonomy',
    maintainer_email='unbiddenautonomy@users.noreply.github.com',
    description='The simulated home, and the light sensor simulator that runs in CI.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'home_sim = bb_sim.home_sim:main',
            'sdf_export = bb_sim.sdf_export:main',
            'map_export = bb_sim.map_export:main',
            'room_tour = bb_sim.room_tour:main',
        ],
    },
)
