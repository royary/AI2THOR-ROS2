from setuptools import setup

package_name = 'ai2thor_ros'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
    ],
    zip_safe=True,
    maintainer='andy',
    maintainer_email='andy@todo.todo',
    description='ROS 2 bridge for AI2-THOR',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ai2thor_bridge = ai2thor_ros.bridge_node:main',
        ],
    },
)

