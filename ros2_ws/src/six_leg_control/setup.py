from setuptools import setup

package_name = 'six_leg_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='screamlab',
    description='Command sources for six_leg (docs/ARCHITECTURE.md 5.7).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'command_player = six_leg_control.command_player:main',
            'policy_runner = six_leg_control.policy_runner:main',
            'experiment = six_leg_control.experiment_cli:main',
            'experiment_start = six_leg_control.experiment_start:main',
            'experiment_recorder = six_leg_control.experiment_recorder:main',
            'experiment_compare = six_leg_control.experiment_compare:main',
            'track_report = six_leg_control.track_report:main',
            'pair_bridge = six_leg_control.pair_bridge:main',
            'bench_noload = six_leg_control.bench_noload:main',
            'bench_analysis = six_leg_control.bench_analysis:main',
        ],
    },
)
