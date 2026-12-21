from setuptools import setup

package_name = 'tron1_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/mjcf.yaml']),
        ('share/' + package_name + '/models', ['models/tron1.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Giorgio Simonini',
    description='MuJoCo simulator of TRON1 behind the limxsdk simulator interface.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'sim_node = tron1_sim.sim_node:main',
        'make_mjcf = tron1_sim.mjcf:main',
    ]},
)
