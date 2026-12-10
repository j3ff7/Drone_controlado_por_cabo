import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'pacote_do_drone'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # Instala os arquivos de Launch
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        
        # Procura qualquer .sdf dentro da pasta worlds e instala na pasta share do pacote
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        
        # Instala os parâmetros junto com a estrutura de diretórios do pacote
        (os.path.join('share', package_name, 'parameters'), glob('tether_package/parameters/*.json')),

        # Instala os modelos de simulação e os arquivos do cabo.
        (os.path.join('share', package_name, 'models'), glob('models/*.*')),
        
        # Instala o arquivo de cabo usado pelo modelo standalone.
        (os.path.join('share', package_name, 'models/Gazebo'), glob('models/Gazebo/*.*')),
        
        # Instala a pasta do drone e suas malhas (meshes)
        (os.path.join('share', package_name, 'models/cable_reel'), glob('models/cable_reel/*.*')),
        (os.path.join('share', package_name, 'models/custom_drone'), glob('models/custom_drone/*.*')),
        (os.path.join('share', package_name, 'models/custom_drone/meshes'), glob('models/custom_drone/meshes/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='seu_nome',
    maintainer_email='seu_email@todo.todo',
    description='Pacote do drone para Iniciação Científica',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sensors = pacote_do_drone.sensors:main',
            'mission_test1 = pacote_do_drone.mission_test1:main',
            'post_validation_mission = '
            'pacote_do_drone.post_validation_mission:main',
            'catenary_validation_mission = '
            'pacote_do_drone.catenary_validation_mission:main',
            'validate_catenary = '
            'pacote_do_drone.validate_catenary:main',
            'validation_collector = pacote_do_drone.validation_collector:main',
            'validate_telemetry = pacote_do_drone.validate_telemetry:main',
            'tether_telemetry = pacote_do_drone.tether_telemetry:main',
            'post_tether_telemetry = '
            'pacote_do_drone.tether_telemetry:main_post',
            'post_telemetry_collector = pacote_do_drone.post_telemetry_collector:main',
        ],
    },
)
