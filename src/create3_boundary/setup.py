from setuptools import find_packages, setup


package_name = 'create3_boundary'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/create3_boundary.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yassine',
    maintainer_email='yassine@example.com',
    description='Create3 adaptation of the TP2 interruptible boundary-following behavior.',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'boundary_follower = create3_boundary.boundary_follower:main',
            'keyboard_listener = create3_boundary.keyboard_listener:main',
        ],
    },
)
