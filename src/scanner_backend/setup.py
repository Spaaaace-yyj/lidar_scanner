from setuptools import setup

setup(
    name='scanner_backend', version='0.2.0', packages=['scanner_backend'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/scanner_backend']),
        ('share/scanner_backend', ['package.xml']),
        ('share/scanner_backend/config', ['config/defaults.json', 'config/lcrm_navigation.urdf',
                                        'config/LCRM_Navigation-LICENSE.txt']),
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='Spaaaace', maintainer_email='yyj051101@outlook.com',
    description='Lidar Scanner local control service', license='BSD-3-Clause',
    entry_points={'console_scripts': ['scanner_backend = scanner_backend.app:main',
                                     'scanner_nav_export = scanner_backend.navigation_export:main',
                                     'scanner_process_pcd = scanner_backend.cloud_processing:main']},
)
