from setuptools import find_packages, setup

package_name = 'smartshield_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cristmax',
    maintainer_email='molnar.roland090@gmail.com',
    description='SmartShield 2D robot szimulacio',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
      entry_points={
        'console_scripts': [
            'simulator_2d = smartshield_sim.simulator_2d:main',
            'visualizer_2d = smartshield_sim.visualizer_2d:main',
            'geometric_lidar = smartshield_sim.geometric_lidar:main',
            'risk_estimator = smartshield_sim.risk_estimator:main',
            'autonomous_navigator = smartshield_sim.autonomous_navigator:main',
            'motion_controller = smartshield_sim.motion_controller:main',
        ],
    },
    
)
