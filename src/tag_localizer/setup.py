from setuptools import setup

package_name = 'tag_localizer'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='GPS-Denied Navigation System',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tag_localizer       = tag_localizer.tag_localizer:main',
            'aruco_localizer     = tag_localizer.aruco_localizer:main',
            'astar_planner       = tag_localizer.astar_planner:main',
            'dwa_controller      = tag_localizer.dwa_controller:main',
            'frontier_explorer   = tag_localizer.frontier_explorer:main',
            'zone_caller         = tag_localizer.zone_caller:main',
            'navigation_manager  = tag_localizer.navigation_manager:main',
        ],
    },
)
