from glob import glob

from setuptools import setup

name = 'mm_mission'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{name}']),
        (f'share/{name}', ['package.xml']),
        (f'share/{name}/launch', glob('launch/*.py')),
        (f'share/{name}/config', glob('config/*')),
    ],
    entry_points={'console_scripts': [
        'detector = mm_mission.detector:main',
        'mission = mm_mission.mission:main',
        'map_tour = mm_mission.map_tour:main',
    ]},
)
