from setuptools import setup

pkg = "wuji_revo2_retarget"
setup(
    name=pkg,
    version="0.1.0",
    packages=[pkg],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + pkg]),
        ("share/" + pkg, ["package.xml", "SOURCE_NOTES.md"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    entry_points={"console_scripts": ["retarget = wuji_revo2_retarget.retarget_node:main"]},
)
