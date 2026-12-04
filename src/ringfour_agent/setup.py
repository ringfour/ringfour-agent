from setuptools import find_packages, setup
from ringfour_agent import AGENT_VERSION

package_name = 'ringfour_agent'

setup(
    name=package_name,
    version=AGENT_VERSION,
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'ringfour-sdk==1.0.3', 'pyyaml>=6'],
    zip_safe=True,
    maintainer='Cristi Dragomir',
    maintainer_email='cristidragomir97@gmail.com',
    description='ringfour agent: robot-agnostic JSON-RPC bridge node',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'ringfour_agent.slam': [
            'slam_toolbox = ringfour_agent.plugins.slam_toolbox:SlamToolboxPlugin',
            'rtabmap = ringfour_agent.plugins.rtabmap:RtabmapPlugin',
        ],
        'ringfour_agent.navigation': [
            'nav2 = ringfour_agent.plugins.nav2:Nav2Plugin',
        ],
        'console_scripts': [
            'agent = ringfour_agent.main:main',
            'ringfour-agent = ringfour_agent.main:main',
            'ringfour-onboard = ringfour_agent.onboard:main',
            # Records a robot: mesh volumes, collision matrix, reach map.
            # A ROS executable because resolving package:// and expanding
            # xacro conditionals is exactly what a ROS environment is for.
            'onboard = ringfour_agent.onboard:main',
        ],
    },
)
