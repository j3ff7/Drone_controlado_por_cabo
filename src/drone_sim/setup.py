import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drone_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # Install launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),

        # Install SDF worlds in the package share directory
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),

        # Install tether parameters
        (os.path.join('share', package_name, 'parameters'), glob('tether_package/parameters/*.json')),

        # Install model files
        (os.path.join('share', package_name, 'models'), glob('models/*.*')),

        # Install generated standalone models
        (os.path.join('share', package_name, 'models/Gazebo'), glob('models/Gazebo/*.*')),

        # Install drone models and meshes
        (os.path.join('share', package_name, 'models/cable_reel'), glob('models/cable_reel/*.*')),
        (os.path.join('share', package_name, 'models/orbit_rover'), glob('models/orbit_rover/*.*')),
        (os.path.join('share', package_name, 'models/custom_drone'), glob('models/custom_drone/*.*')),
        (os.path.join('share', package_name, 'models/custom_drone/meshes'), glob('models/custom_drone/meshes/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project contributors',
    maintainer_email='nilson101704@gmail.com',
    description='Tethered drone simulation and validation',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sensors = drone_sim.sensors:main',
            'garden_pose_bridge = drone_sim.garden_pose_bridge:main',
            'mission_test1 = drone_sim.mission_test1:main',
            'post_validation_mission = '
            'drone_sim.post_validation_mission:main',
            'catenary_validation_mission = '
            'drone_sim.catenary_validation_mission:main',
            'validate_catenary = '
            'drone_sim.validate_catenary:main',
            'validation_collector = drone_sim.validation_collector:main',
            'validate_telemetry = drone_sim.validate_telemetry:main',
            'tether_telemetry = drone_sim.tether_telemetry:main',
            'tether_angle_sensor = drone_sim.tether_angle_sensor:main',
            'rover_orbit = drone_sim.rover_orbit:main',
            'post_tether_telemetry = drone_sim.tether_telemetry:main_post',
            'post_telemetry_collector = drone_sim.post_telemetry_collector:main',
        ],
    },
)
