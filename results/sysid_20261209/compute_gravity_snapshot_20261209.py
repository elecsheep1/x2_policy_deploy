import numpy as np,xml.etree.ElementTree as E,json
from pathlib import Path
root=Path('/home/esheep/project/x2_policy_deploy');p=root/'results/sysid_20261209/gravity_pose_capture_20261209.json';capture=json.loads(p.read_text());q={n:v['mean'] for n,v in capture['joints'].items()}
r=E.parse(root/'reference/official_20261208/agibot_x2_urdf/X2_URDF-v1.4.0/X2-Ultra.urdf').getroot();links={l.get('name'):l for l in r.findall('link')};parent={};children={}
for j in r.findall('joint'):parent[j.find('child').get('link')]=j;children.setdefault(j.find('parent').get('link'),[]).append(j)
def rot(axis,a):
 axis=np.array(axis,dtype=float);axis/=np.linalg.norm(axis);x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]]);return np.eye(3)+np.sin(a)*K+(1-np.cos(a))*K@K
def origin(j):
 o=j.find('origin');T=np.eye(4)
 if o is not None:
  T[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ');a=np.fromstring(o.get('rpy','0 0 0'),sep=' ');T[:3,:3]=rot([0,0,1],a[2])@rot([0,1,0],a[1])@rot([1,0,0],a[0])
 return T
def tf(j):
 T=origin(j)
 if j.get('type') in ('revolute','continuous'):T[:3,:3]=T[:3,:3]@rot(np.fromstring(j.find('axis').get('xyz'),sep=' '),q.get(j.get('name'),0))
 return T
el=next(j for j in r.findall('joint') if j.get('name')=='left_elbow_joint');chain=[];n=el.find('parent').get('link')
while n in parent:j=parent[n];chain.append(j);n=j.find('parent').get('link')
T=np.eye(4);waist_R=np.eye(3)
for j in reversed(chain):
 T=T@tf(j)
 if j.get('name')=='waist_roll_joint':waist_R=T[:3,:3].copy()
J=T@origin(el);axis=J[:3,:3]@np.fromstring(el.find('axis').get('xyz'),sep=' ');pivot=J[:3,3];parts=[];stack=[(el.find('child').get('link'),T@tf(el))]
while stack:
 n,M=stack.pop();i=links[n].find('inertial')
 if i is not None:parts.append((n,float(i.find('mass').get('value')),(M@np.r_[np.fromstring(i.find('origin').get('xyz'),sep=' '),1])[:3]))
 stack.extend((j.find('child').get('link'),M@tf(j)) for j in children.get(n,[]))
# Factory matrices pasted by user, 2026-08-02. Interpretation is conditional:
# R maps raw sensor vectors into their corresponding local model links.
Rw=np.array([[.99993628064536,-.000062791026863187,-.011288521001919849],[0,.99998453033151535,-.005562292482304424],[.011288695634298936,.005561938056617133,.99992081196259264]])
Rc=np.array([[.99988204177807039,.00010782170977792091,.015358740319310182],[0,.99997535917833025,-.00702004531106238],[-.015359118780617059,.007019217238999622,.99985740386298816]])
gs={}
for name,R in [('torso',Rw),('chest',Rc)]:
 a=np.array(capture['imu'][name]['a_mean']);g=-9.80665*a/np.linalg.norm(a)
 gs[name+'_raw_assumed_link']=g if name=='torso' else waist_R@g
 gs[name+'_factory_R_assumed_local']=R@g if name=='torso' else waist_R@R@g
out={'method':'sum joint_axis dot ((COM - elbow_origin) cross mass*gravity); holding torque = negative external gravity torque','joint_pose_source':str(p),'mode':'STAND_DEFAULT','downstream_mass_kg':sum(m for _,m,_ in parts),'gravity_estimates':{},'assumptions':['Static accelerometer measures opposite gravity.','torso sensor is mapped to pelvis/root; chest sensor mapped to link above waist.','Factory R matrices from user pasted calibration; whether published IMU is already rotated has not been verified.','No verified joint-zero, model inertial calibration or drive torque calibration. These are sensitivity scenarios, not compensation commands.']}
for name,g in gs.items():
 external=sum(float(axis@np.cross(c-pivot,m*g)) for _,m,c in parts)
 out['gravity_estimates'][name]={'root_gravity_m_s2':g.tolist(),'external_gravity_torque_Nm':external,'holding_torque_Nm':-external}
x=gs['torso_factory_R_assumed_local'];y=gs['chest_factory_R_assumed_local'];out['gravity_direction_disagreement_deg']=float(np.degrees(np.arccos(np.clip(x@y/np.linalg.norm(x)/np.linalg.norm(y),-1,1))))
print(json.dumps(out,indent=2))
with (p.parent/'left_elbow_gravity_estimate_20261209.json').open('x') as f:f.write(json.dumps(out,indent=2)+'\n')
