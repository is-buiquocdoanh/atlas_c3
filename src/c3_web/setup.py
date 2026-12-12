from glob import glob

from setuptools import setup

package_name = "c3_web"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/web", glob("web/*")),
        ("share/" + package_name + "/systemd", glob("systemd/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jayson",
    maintainer_email="you@example.com",
    description="Web dieu khien robot atlas_c3",
    license="MIT",
    entry_points={"console_scripts": ["server = c3_web.server:main"]},
)
