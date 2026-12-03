from setuptools import setup
setup(
    name="candidate", version="0.0.1", packages=["candidate"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/candidate"]),
                ("share/candidate", ["package.xml"])],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": ["segmenter = candidate.segmenter:main"]},
)
