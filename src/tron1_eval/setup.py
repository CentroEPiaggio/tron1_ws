from setuptools import setup

package_name = 'tron1_eval'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/scenarios.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Giorgio Simonini',
    description='Evaluation scenarios, metrics and comparison report for the TRON1 controllers.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'scenario_runner = tron1_eval.scenario_runner:main',
        'report = tron1_eval.report:main',
        'check_sim = tron1_eval.check_sim:main',
        'check_wheels = tron1_eval.check_wheels:main',
    ]},
)
