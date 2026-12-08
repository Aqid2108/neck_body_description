import sys, struct, numpy as np, xml.etree.ElementTree as ET, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import os; PKG=os.environ.get('PKG','C:/Users/aqidR/neck_body_ros2_ws/src/neck_body_description/')
q=dict(lower_pitch_joint=float(sys.argv[1]),upper_pitch_joint=float(sys.argv[2]),head_yaw_joint=float(sys.argv[3]))
out=sys.argv[4]
s=open(PKG+'urdf/neck_body.urdf.xacro').read()
s=s[s.index('<!-- base_link'):s.index('<xacro:if value="$(arg use_gazebo)">')]
root=ET.fromstring('<r>'+s+'</r>')
def rot(ax,a):
    ax=np.array(ax)/np.linalg.norm(ax); K=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
    return np.eye(3)+np.sin(a)*K+(1-np.cos(a))*K@K
T={'base_link':(np.eye(3),np.zeros(3))}
for j in root.findall('joint'):
    p=j.find('parent').get('link'); c=j.find('child').get('link')
    xyz=np.array(list(map(float,j.find('origin').get('xyz').split()))); ax=list(map(float,j.find('axis').get('xyz').split()))
    R,t=T[p]; T[c]=(R@rot(ax,q[j.get('name')]), t+R@xyz)
def stl(p):
    b=open(p,'rb').read(); n=struct.unpack('<I',b[80:84])[0]
    return np.frombuffer(b[84:],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]),count=n)['v'].reshape(-1,3,3)
fig=plt.figure(figsize=(8,8)); a=fig.add_subplot(111,projection='3d')
cols={'base_link':'#444','pan_link':'#8a8a90','mid_link':'#666','head_link':'#c8c8cc'}
for ln,(R,t) in T.items():
    tr=stl(PKG+f'meshes/collision/{ln}.stl')@R.T+t
    n=np.cross(tr[:,1]-tr[:,0],tr[:,2]-tr[:,0]); n/=np.linalg.norm(n,axis=1,keepdims=True)+1e-12
    base=np.array(matplotlib.colors.to_rgb(cols[ln])); lit=0.35+0.65*np.abs(n@np.array([0.4,-0.5,0.77]))
    a.add_collection3d(Poly3DCollection(tr,facecolors=np.clip(base[None]*lit[:,None]*1.3,0,1),edgecolor='none'))
    a.scatter(*t,color='red',s=30)
a.set_xlim(-0.25,0.15);a.set_ylim(-0.35,0.05);a.set_zlim(0,0.4);a.set_box_aspect((1,1,1))
a.view_init(elev=30,azim=float(sys.argv[5]) if len(sys.argv)>5 else -50); a.set_xlabel('x');a.set_ylabel('y');a.set_zlabel('z')
plt.title(f'q={list(q.values())}'); plt.savefig(out,dpi=80)
