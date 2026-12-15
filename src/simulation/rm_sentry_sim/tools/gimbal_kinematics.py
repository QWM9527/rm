#!/usr/bin/env python3
"""Ideal gimbal linkage geometry for preview only; no dynamics or collision.

The input yaw, fold q1 and elevation beta are degrees.  The returned 4x4
matrices transform points in the original gimbal frame into the ideal pose.
"""
import json
import math
from pathlib import Path
import numpy as np

DEFAULT_DATA = Path(__file__).resolve().parents[1] / 'gimbal_preview/gimbal_kinematics.json'


def translation(v):
    h=np.eye(4);h[:3,3]=v;return h


def rotation_about(point, axis, degrees):
    axis=np.asarray(axis,dtype=float);axis/=np.linalg.norm(axis)
    x,y,z=axis;t=math.radians(degrees);c=math.cos(t);s=math.sin(t);v=1-c
    r=np.array([[x*x*v+c,x*y*v-z*s,x*z*v+y*s],
                [y*x*v+z*s,y*y*v+c,y*z*v-x*s],
                [z*x*v-y*s,z*y*v+x*s,z*z*v+c]])
    h=np.eye(4);h[:3,:3]=r
    return translation(point) @ h @ translation(-np.asarray(point))


def point(transform,p):
    return (transform @ np.array([*p,1.0]))[:3]


class GimbalKinematics:
    def __init__(self, path=DEFAULT_DATA):
        self.data=json.loads(Path(path).read_text())
        self.joints={j['name']:j for j in self.data['joints']}
        self.origins={k:np.asarray(v,dtype=float) for k,v in self.data['origins_m'].items()}

    def solve(self,yaw,q1,beta,*,enforce_limits=True,motor_yaw=None):
        if not all(math.isfinite(x) for x in (yaw,q1,beta)): raise ValueError('angles must be finite')
        if enforce_limits and not (-5<=yaw<=5 and 0<=q1<=30 and -5<=beta<=5):
            raise ValueError('preview software limits: yaw ±5°, q1 0–30°, beta ±5°')
        if motor_yaw is None: motor_yaw=yaw
        if not math.isfinite(motor_yaw): raise ValueError('motor angle must be finite')
        j=self.joints
        anchor=lambda name: np.asarray(j[name]['point_m'],dtype=float)
        axis=np.asarray(j['FoldDrive']['axis'],dtype=float)
        yaw_tf=rotation_about(anchor('Yaw2Output'),[0,0,1],yaw)
        motor_tf=rotation_about(anchor('GM6020Input'),[0,0,1],motor_yaw)
        crank=rotation_about(anchor('FoldDrive'),axis,q1)
        arm=rotation_about(anchor('ArmBase'),axis,q1)
        coupler=translation(point(crank,anchor('CrankCoupler'))-anchor('CrankCoupler'))
        uwb=translation(point(crank,anchor('CrankUWB'))-anchor('CrankUWB'))
        head=arm @ rotation_about(anchor('HeadPitch'),axis,beta-q1)
        base_anchor=anchor('GasBase'); head_initial=anchor('GasArm');head_final=point(arm,head_initial)
        original=head_initial-base_anchor; target=head_final-base_anchor
        # Only rotation in the linkage plane is modeled; axial extension is free.
        angle=math.degrees(math.atan2(float(np.dot(axis,np.cross(original,target))),float(np.dot(original,target))))
        barrel=rotation_about(base_anchor,axis,angle)
        rod=translation(head_final-point(barrel,head_initial)) @ barrel
        return {'G04':np.eye(4),'G21':motor_tf,'G20':yaw_tf,
                'G14':yaw_tf@crank,'G06':yaw_tf@coupler,'G03':yaw_tf@arm,
                'G05':yaw_tf@uwb,'G00':yaw_tf@head,'G13':yaw_tf@barrel,'G12':yaw_tf@rod}

    def origin_positions(self, transforms):
        return {body:point(transforms[body],origin) for body,origin in self.origins.items()}

    def joint_residuals(self, transforms):
        residuals={}
        for name,j in self.joints.items():
            p=np.asarray(j['point_m']);delta=point(transforms[j['g1']],p)-point(transforms[j['g0']],p)
            if j['type']=='prismatic':
                axis=transforms[j['g0']][:3,:3] @ np.asarray(j['axis']);axis/=np.linalg.norm(axis)
                delta=delta-axis*np.dot(delta,axis)
            residuals[name]=float(np.linalg.norm(delta))
        return residuals
