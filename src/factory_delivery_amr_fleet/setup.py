from setuptools import setup
name = "factory_delivery_amr_fleet"
setup(name=name, version="0.1.0", packages=[name],
      data_files=[("share/ament_index/resource_index/packages", ["resource/"+name]),
                  ("share/"+name, ["package.xml"])],
      install_requires=["setuptools"], zip_safe=True,
      entry_points={"console_scripts":["fleet_manager = "+name+".node:main","swarm_nav2_bridge = "+name+".swarm_bridge:main"]})
