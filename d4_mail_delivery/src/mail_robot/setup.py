from setuptools import find_packages, setup

package_name = 'mail_robot'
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
    description='D4 Bayesian localization and robot demo',
    license='Proprietary',
    entry_points={'console_scripts': [
        'mail_robot = mail_robot.mail_robot:main',
        'drive_test = mail_robot.mail_robot:drive_main',
        'belief_plot = mail_robot.belief_plot:main',
        'calibrate_colors = mail_robot.colors:calibrate_main',
        'color_monitor = mail_robot.colors:monitor_main',
    ]},
)
