import os # <--- IMPORTANTE: Necesario para manejar rutas de carpetas
from glob import glob # <--- IMPORTANTE: Necesario para encontrar todos los archivos .launch.py
from setuptools import find_packages, setup

package_name = 'bring_up_drone'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Esta línea es la que "instala" tus archivos launch en el sistema
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khronoslaptop',
    maintainer_email='fernandochicaiza137@gmail.com',
    description='Paquete de orquestación para el drone SJTU',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Aquí irían scripts de python si tuvieras nodos ejecutables
        ],
    },
)
