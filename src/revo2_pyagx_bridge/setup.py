from setuptools import setup

pkg = "revo2_pyagx_bridge"
setup(
    name=pkg,
    version="0.1.0",
    packages=[pkg],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + pkg]),
        ("share/" + pkg, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    entry_points={"console_scripts": ["revo2_bridge = revo2_pyagx_bridge.bridge_node:main"]},
)
