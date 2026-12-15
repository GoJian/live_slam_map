from glob import glob
from setuptools import setup

PKG = "x650_live_map"
setup(
    name=PKG, version="0.1.0", packages=[PKG],
    data_files=[("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
                (f"share/{PKG}", ["package.xml"]),
                (f"share/{PKG}/launch", glob("launch/*.py")),
                (f"share/{PKG}/config", glob("config/*.yaml"))],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": [f"status_bridge = {PKG}.status_bridge:main",
                                    f"map_keeper = {PKG}.map_keeper:main",
                                    f"live_map_export = {PKG}.product:export_main",
                                    f"live_map_replay = {PKG}.replay:main"]},
)
