from setuptools import find_packages, setup

package_name = 'paletizado_jugos'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='iudc',
    maintainer_email='iudc@todo.com',
    description='Sistema de vision y control para paletizado de jugos',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vision_camara = paletizado_jugos.vision_node:main',
            'dobot_control = paletizado_jugos.dobot_node:main',
            'calibracion = paletizado_jugos.calibration_node:main',
            'alinear = paletizado_jugos.alignment_node:main',
            'validate_calibration = paletizado_jugos.validate_calibration_node:main',
            'test_tag99 = paletizado_jugos.test_tag99_node:main',
        ],
    },
)
