from setuptools import find_packages, setup

package_name = 'tigo_control'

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
    maintainer='montenegro',
    maintainer_email='alytheophilo@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rectangle_node = tigo_control.rectangle_node:main',
            'rectangle_turn_node = tigo_control.rectangle_turn_node:main',
        ],
    },
)
