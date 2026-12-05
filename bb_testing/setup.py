from setuptools import find_packages, setup

package_name = 'bb_testing'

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
    description='Stub servers, a mock safety bridge and the contract table, for tests only.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stub_servers = bb_testing.stub_servers:main',
            'mock_safety_bridge = bb_testing.mock_safety_bridge:main',
        ],
    },
)
