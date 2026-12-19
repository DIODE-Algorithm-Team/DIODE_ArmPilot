from setuptools import find_packages, setup

package_name = 'diode_arm_teleop_app'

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
    maintainer='hgj',
    maintainer_email='2425721741@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ar_teleop_node = diode_arm_teleop_app.ar_teleop_node:main',
            'semi_auto_node = diode_arm_teleop_app.semi_auto_node:main',
            'serial_mcu_sim = diode_arm_teleop_app.serial_mcu_sim:main'
        ],
    },
)
