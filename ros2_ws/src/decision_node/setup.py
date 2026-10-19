from setuptools import setup

package_name = "decision_node"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="member_TODO",
    maintainer_email="todo@example.com",
    description="SLM decision layer: prompts, Ollama client, stages A0 to A3, exit plan, waypoint executor",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": ['a0_node = decision_node.a0_node:main',]},
)
