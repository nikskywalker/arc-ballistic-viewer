from setuptools import setup

package_name = 'arc_debugger'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name, package_name + '.library'],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'viewer = arc_debugger.ballistic_viewer_node:main',
            'filter = arc_debugger.bbox_filter_node_plus_shooting:main',
        ],
    },
)