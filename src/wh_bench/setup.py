from setuptools import find_packages, setup

setup(
    name='wh_bench',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/wh_bench']),
                ('share/wh_bench', ['package.xml'])],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Stavyansh',
    description='Benchmark harness for the warehouse fleet',
    license='Apache-2.0',
    entry_points={'console_scripts': ['odom_loop = wh_bench.odom_loop_node:main',
                                      'map_drive = wh_bench.map_drive_node:main',
                                      'nav_goals = wh_bench.nav_goals_node:main']},
)
