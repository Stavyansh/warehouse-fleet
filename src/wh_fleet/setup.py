from glob import glob

from setuptools import find_packages, setup

setup(
    name='wh_fleet',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/wh_fleet']),
                ('share/wh_fleet', ['package.xml']),
                ('share/wh_fleet/config', glob('config/*')),
                ('share/wh_fleet/launch', glob('launch/*'))],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Stavyansh',
    description='Open-RMF nav graph, fleet adapter and task tools for the warehouse fleet',
    license='Apache-2.0',
    entry_points={'console_scripts': ['make_graph = wh_fleet.graph:main',
                                      'fleet_adapter = wh_fleet.adapter:main',
                                      'dispatch = wh_fleet.tasks:main',
                                      'bench = wh_fleet.bench:main',
                                      'make_orders = wh_fleet.orders:main',
                                      'harness = wh_fleet.harness:main',
                                      'people = wh_fleet.people:main']},
)
