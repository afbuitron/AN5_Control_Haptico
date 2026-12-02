from setuptools import setup

package_name = 'an5_trials'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/marcas_plantilla.yaml', 'config/sus_plantilla.csv', 'config/nasa_tlx_plantilla.csv']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AN5 - Unicauca',
    maintainer_email='360355132+afbuitron@users.noreply.github.com',
    description='Pruebas experimentales del AN5',
    license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'trial_logger = an5_trials.trial_logger:main',
        'trial_cli = an5_trials.trial_cli:main',
        'registrar_marca = an5_trials.registrar_marca:main',
        'analizar_pruebas = an5_trials.analizar_pruebas:main',
        'cuestionarios = an5_trials.cuestionarios:main',
    ]},
)
