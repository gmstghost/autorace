from setuptools import find_packages, setup

package_name = 'autorace'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jibak',
    maintainer_email='jibak@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'intersection = autorace.missions.intersection:main',
            'line_tracing = autorace.missions.line_tracing:main',
            'traffic_light = autorace.missions.traffic_light:main',
            'color_picker = autorace.color_picker:main',
        ],
    },
)
