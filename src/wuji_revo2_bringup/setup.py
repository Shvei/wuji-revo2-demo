from glob import glob

from setuptools import setup

pkg = "wuji_revo2_bringup"
setup(
    name=pkg,
    version="0.1.0",
    packages=[pkg],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + pkg]),
        ("share/" + pkg, ["package.xml"]),
        ("share/" + pkg + "/launch", glob("launch/*.launch.py")),
        ("share/" + pkg + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    entry_points={"console_scripts": ["mock_glove = wuji_revo2_bringup.mock_glove:main"]},
)
