"""Read-only geometric representation of the G1. SI metres and radians."""
import json
import math

import numpy as np


def rotation(vector, angle):
    x, y, z = vector
    skew = np.array(((0., -z, y), (z, 0., -x), (-y, x, 0.)))
    return np.eye(3) + math.sin(angle)*skew + (1.-math.cos(angle))*(skew@skew)


def quaternion(matrix):
    # Choose the largest quaternion component; stays well-conditioned near pi.
    r = matrix[:3,:3]
    scores = [r[0,0]-r[1,1]-r[2,2], r[1,1]-r[2,2]-r[0,0],
              r[2,2]-r[0,0]-r[1,1], np.trace(r)]
    i = int(np.argmax(scores))
    q = np.zeros(4)
    q[i] = .5*math.sqrt(1.+scores[i])
    div = 4.*q[i]
    if i == 3:
        q[:3] = [(r[2,1]-r[1,2])/div, (r[0,2]-r[2,0])/div, (r[1,0]-r[0,1])/div]
    else:
        j, k = (i+1)%3, (i+2)%3
        q[j], q[k] = (r[j,i]+r[i,j])/div, (r[k,i]+r[i,k])/div
        q[3] = (r[k,j]-r[j,k])/div
    return (q/np.linalg.norm(q)).round(8).tolist()


def transform(xyz, xyzw):
    coords = np.asarray(xyz, dtype=float)
    q = np.asarray(xyzw, dtype=float)
    norm = np.linalg.norm(q)
    if (coords.shape != (3,) or q.shape != (4,) or not np.isfinite(coords).all()
            or not np.isfinite(norm) or abs(norm-1.) > .01):
        raise ValueError('invalid rigid transform')
    x,y,z,w = q/norm
    m = np.eye(4)
    m[:3,:3] = [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]
    m[:3,3] = coords
    return m


def inverse(matrix):
    m = np.eye(4)
    m[:3,:3] = matrix[:3,:3].T
    m[:3,3] = -m[:3,:3] @ matrix[:3,3]
    return m


def pose_json(matrix):
    return dict(xyz=matrix[:3,3].round(6).tolist(), quat_xyzw=quaternion(matrix))


class G1Model:
    def __init__(self, filename):
        with open(filename, encoding='utf8') as source:
            data = json.load(source)
        self.source = data['source_urdf']
        self.checksum = data['source_sha256']
        self.tree = []
        self.parents = {'pelvis':None}
        self.soles = data['sole_contacts']
        ordered = sorted((row['index'],row['name']) for row in data['joints'] if 'index' in row)
        if [i for i,name in ordered] != list(range(29)):
            raise ValueError('model must contain 29 indexed G1 joints')
        self.names = [name for i,name in ordered]
        for row in data['joints']:
            name, parent = row['child'], row['parent']
            if parent not in self.parents or name in self.parents:
                raise ValueError('invalid ordered link tree')
            r,p,y = row['rpy']
            rest = np.eye(4)
            rest[:3,:3] = rotation((0,0,1),y) @ rotation((0,1,0),p) @ rotation((1,0,0),r)
            rest[:3,3] = row['xyz']
            axis = np.asarray(row.get('axis', [0,0,0]))
            if 'index' in row and abs(np.linalg.norm(axis)-1.)>.001:
                raise ValueError('invalid revolute axis')
            self.tree.append((name,parent,row.get('index'),axis,rest))
            self.parents[name]=parent

    def forward(self, angles):
        if len(angles)!=29 or not np.isfinite(angles).all():
            raise ValueError('invalid G1 motor state')
        poses={'pelvis':np.eye(4)}
        for child,parent,index,axis,rest in self.tree:
            pose=poses[parent] @ rest
            if index is not None:
                pose[:3,:3] = pose[:3,:3] @ rotation(axis,angles[index])
            poses[child]=pose
        return poses

    def geometry(self, angles, frame_from_lidar=None):
        poses=self.forward(angles)
        if frame_from_lidar is not None:
            # Anchor at the measured LiDAR. The moving waist is already in pelvis->LiDAR.
            frame_from_pelvis=frame_from_lidar @ inverse(poses['mid360_link'])
            poses={name:frame_from_pelvis @ pose for name,pose in poses.items()}
        links=[dict(name=name,parent=self.parents[name],**pose_json(matrix)) for name,matrix in poses.items()]
        segments=[]
        sole_bottoms=[]
        def origin(name):
            return poses[name][:3,3]
        def add(a,b,r,kind):
            segments.append(dict(a=a.round(6).tolist(),b=b.round(6).tolist(),radius_m=r,kind=kind))
        for side,hand in (('left','L'),('right','R')):
            for child,parent,_,_,_ in self.tree:
                if not child.startswith(side+'_'):
                    continue
                if any(j in child for j in ('hip','knee','ankle')):
                    kind,r='leg',.046
                elif any(j in child for j in ('shoulder','elbow','wrist')):
                    kind,r='arm',.031
                else:
                    continue
                if np.linalg.norm(origin(child)-origin(parent))>.005:
                    add(origin(parent),origin(child),r,kind)
            wrist=origin(side+'_wrist_yaw_link')
            palm=origin(hand+'_hand_base_link')
            add(wrist,palm,.033,'hand')
            # Four URDF collision-contact centres bound each sole.
            ankle=poses[side+'_ankle_roll_link']
            sole=np.asarray(self.soles[side])@ankle[:3,:3].T+ankle[:3,3]
            # The four official ankle collision spheres each have a 5 mm radius.
            sole_bottoms.append(float(sole[:,2].min())-.005)
            add(sole[:2].mean(axis=0),sole[2:].mean(axis=0),.029,'foot')
        shoulders=(origin('left_shoulder_pitch_link')+origin('right_shoulder_pitch_link'))/2
        add(origin('pelvis'),shoulders,.093,'trunk')
        add(shoulders,origin('mid360_link'),.069,'head')
        sensors=[dict(name=name,link=link,**pose_json(poses[link]),role=role)
                 for name,link,role in [('Mid-360','mid360_link','map_registration'),
                                        ('D435i','d435_link','mount_only')]]
        return dict(links=links,segments=segments,sensors=sensors,
                    sole_z_m=min(sole_bottoms) if frame_from_lidar is not None else None,
                    joints_rad=dict(zip(self.names, [round(q,7) for q in angles])))
