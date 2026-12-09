from setuptools import find_packages, setup

package_name = 'bb_bench'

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
    maintainer='unbiddenautonomy',
    maintainer_email='unbiddenautonomy@users.noreply.github.com',
    description='Bench tools for the base that run on the simulated robot and the real one.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'calibrate_odometry = bb_bench.calibrate_odometry:main',
            'base_checks = bb_bench.base_checks:main',
        ],
    },
)
