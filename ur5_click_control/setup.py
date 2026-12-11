from setuptools import find_packages, setup

package_name = 'ur5_click_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gitownik3000',
    maintainer_email='parzykrzysztof@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'click_node = ur5_click_control.click_node:main',
	    'arm_node = ur5_click_control.arm_node:main',
            'aruco_node = ur5_click_control.aruco_node:main',
        ],
    },
)
