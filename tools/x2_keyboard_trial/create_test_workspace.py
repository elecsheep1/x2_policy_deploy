#!/usr/bin/env python3
"""Create local SDK-derived message workspace for isolated fake-system tests."""
import argparse,re,zipfile
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--sdk',required=True,type=Path);p.add_argument('--workspace',required=True,type=Path);a=p.parse_args()
a.workspace.mkdir(parents=True,exist_ok=False);pkg=a.workspace/'src/aimdk_msgs';pkg.mkdir(parents=True)
with zipfile.ZipFile(a.sdk) as z:
    available={}
    for name in z.namelist():
        if '/interface/' in name and name.endswith(('.msg','.srv')):available[Path(name).name]=name
    pending=['JointStateArray.msg','JointCommandArray.msg','GetSystemState.srv','MigrateSystemState.srv','GetMcAction.srv'];done=set()
    while pending:
        name=pending.pop()
        if name in done:continue
        raw=z.read(available[name]).decode();kind='srv' if name.endswith('.srv') else 'msg';target=pkg/kind/name;target.parent.mkdir(exist_ok=True);target.write_text(raw);done.add(name)
        for line in raw.splitlines():
            line=line.split('#',1)[0].strip()
            if not line or line=='---':continue
            typ=re.split(r'\[|<=',line.split()[0])[0].split('/')[-1]
            dep=typ+'.msg'
            if dep in available and dep not in done:pending.append(dep)
files=sorted(str(f.relative_to(pkg)) for f in pkg.rglob('*') if f.suffix in ('.msg','.srv'))
(pkg/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.8)\nproject(aimdk_msgs)\nfind_package(ament_cmake REQUIRED)\nfind_package(rosidl_default_generators REQUIRED)\nfind_package(builtin_interfaces REQUIRED)\nrosidl_generate_interfaces(${PROJECT_NAME} '+' '.join('"'+f+'"' for f in files)+' DEPENDENCIES builtin_interfaces)\nament_export_dependencies(rosidl_default_runtime)\nament_package()\n')
(pkg/'package.xml').write_text('<?xml version="1.0"?><package format="3"><name>aimdk_msgs</name><version>0.0.0</version><description>SDK-derived test messages only</description><maintainer email="local@example.com">local</maintainer><license>Apache-2.0</license><buildtool_depend>ament_cmake</buildtool_depend><buildtool_depend>rosidl_default_generators</buildtool_depend><depend>builtin_interfaces</depend><exec_depend>rosidl_default_runtime</exec_depend><member_of_group>rosidl_interface_packages</member_of_group></package>')
print('SDK test interfaces:',len(files))
