from setuptools import setup

package_name = 'musashi_sim_support'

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
    maintainer='Engineer',
    maintainer_email='engineer@hibikino-musashi.org',
    description='Simulation helper nodes (truth perception, team relay)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'truth_perception = musashi_sim_support.truth_perception:main',
            'team_relay = musashi_sim_support.team_relay:main',
            'mock_sim = musashi_sim_support.mock_sim:main',
            'cmd_mux = musashi_sim_support.cmd_mux:main',
        ],
    },
)
