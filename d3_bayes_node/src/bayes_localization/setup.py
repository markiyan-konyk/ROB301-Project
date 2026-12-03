from setuptools import find_packages, setup

package_name = 'bayes_localization'
setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROB301 team',
    maintainer_email='rob301@example.com',
    description='D3 Bayesian localization and robot demo',
    license='Proprietary',
    entry_points={'console_scripts': [
        'localizer = bayes_localization.localizer:main',
        'belief_plot = bayes_localization.belief_plot:main',
        'calibrate_colors = bayes_localization.colors:calibrate_main',
        'color_monitor = bayes_localization.colors:monitor_main',
    ]},
)
