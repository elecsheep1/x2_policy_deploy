#!/usr/bin/env python3
"""Create isolated build workspace using a six-message subset of the SDK."""
import argparse,shutil
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__);p.add_argument('workspace',type=Path);a=p.parse_args()
root=Path(__file__).resolve().parents[3];w=a.workspace.resolve();w.mkdir(parents=True,exist_ok=False)
m=w/'src/aimdk_msgs';(m/'msg').mkdir(parents=True)
base=root/'aimdk-extra/x2_rl_deploy/aimdk_msgs/interface/robot'
for n in ['DomainErrorState','JointStateArray','JointState','JointCommandArray','JointCommand']:
 shutil.copy2(base/'hal/msg'/f'{n}.msg',m/'msg'/f'{n}.msg')
shutil.copy2(base/'common/msg/MessageHeader.msg',m/'msg/MessageHeader.msg')
(m/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.8)\nproject(aimdk_msgs)\nfind_package(ament_cmake REQUIRED)\nfind_package(rosidl_default_generators REQUIRED)\nfind_package(builtin_interfaces REQUIRED)\nrosidl_generate_interfaces(${PROJECT_NAME} '+' '.join('"msg/'+p.name+'"' for p in (m/'msg').glob('*.msg'))+' DEPENDENCIES builtin_interfaces)\nament_export_dependencies(rosidl_default_runtime)\nament_package()\n')
(m/'package.xml').write_text('<?xml version="1.0"?><package format="3"><name>aimdk_msgs</name><version>0.0.0</version><description>Local test message subset</description><maintainer email="x@example.com">local</maintainer><license>Apache-2.0</license><buildtool_depend>ament_cmake</buildtool_depend><buildtool_depend>rosidl_default_generators</buildtool_depend><depend>builtin_interfaces</depend><exec_depend>rosidl_default_runtime</exec_depend><member_of_group>rosidl_interface_packages</member_of_group></package>')
(w/'src/x2_pd_lab').symlink_to(root/'tools/x2_pd_deploy/ros_adapter',target_is_directory=True)
print(w)
