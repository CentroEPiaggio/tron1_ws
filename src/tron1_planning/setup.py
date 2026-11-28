from setuptools import setup

package_name = 'tron1_planning'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Giorgio Simonini',
    description='High-level references and teleop for TRON1.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['teleop = tron1_planning.teleop:main']},
)
