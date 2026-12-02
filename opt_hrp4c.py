exec(open('/choreonoid_ws/install/share/irsl_choreonoid/sample/irsl_import.py').read())
import numpy
import torch
import math

import smplx_util
from irsl_robots.hrp4c_model import HRP4C

robot=HRP4C()
cds = coordinates(fv(0.5, 0.5, 0.5, -0.5))
robot.rootCoords(cds)
robot.larm.angleVector(fv(0,  PI/2*0.951, 0, 0, 0, 0))
robot.rarm.angleVector(fv(0, -PI/2*0.951, 0, 0, 0, 0))

L_ANKLE_R = robot.link('L_ANKLE_R')
# R_ANKLE_R = robot.link('R_ANKLE_R')

L_HIP_Y = robot.link('L_HIP_Y')
# R_HIP_Y = robot.link('R_HIP_Y')

L_SHOULDER_P = robot.link('L_SHOULDER_P')
#R_SHOULDER_P = robot.link('L_SHOULDER_P')
L_WRIST_R = robot.link('L_WRIST_R')
#R_WRIST_R = robot.link('L_WRIST_R')

#CHEST_P = robot.link('CHEST_P').getCoords()
NECK_P  = robot.link('NECK_P')

def eval_model(joint_pos, varbose=False):
    h_hip = smplx_util.getHip(joint_pos)
    h_hip[0] = 0.0##LR
    cds.locate(h_hip, coordinates.wrt.world)
    robot.rootCoords(cds)
    #
    h_ankle = smplx_util.getAnkle(joint_pos)
    #smplx_util.getCollar(joint_pos)
    #
    h_shoulder = smplx_util.getShoulder(joint_pos)
    h_shoulder[0] = 0 ## only height
    h_shoulder[2] = 0
    #smplx_util.getElbow(joint_pos)
    h_wrist = smplx_util.getWrist(joint_pos)
    h_wrist[2] = 0 ##
    #
    h_neck = (smplx_util.getNeck(joint_pos) + 2*smplx_util.getHead(joint_pos))/3
    h_neck[0] = 0.0#only height
    h_neck[2] = 0.0#
    #
    # Robot
    #
    h_tgt = smplx_util.getAnkle(joint_pos)
    r_tgt = L_ANKLE_R.getCoords().pos
    src   = L_HIP_Y.getCoords().pos
    h_diff=h_tgt - src
    r_diff=r_tgt - src
    h_dist=numpy.linalg.norm(h_tgt - src)
    r_dist=numpy.linalg.norm(r_tgt - src)
    av = robot.lleg.angleVector()
    av[2] = - math.asin(h_diff[2]/h_dist)
    av[1] = math.asin(h_diff[0]/h_dist) - math.asin(r_diff[0]/r_dist)
    robot.lleg.angleVector(av)
    r_ankle = L_ANKLE_R.getCoords().pos
    ## reset angles
    av[0] = 0.0
    av[1] = 0.0
    robot.lleg.angleVector(av)
    #
    r_shoulder = L_SHOULDER_P.getCoords().pos
    r_shoulder[0] = 0 ## only height
    r_shoulder[2] = 0
    h_tgt = smplx_util.getWrist(joint_pos)
    r_tgt = L_WRIST_R.getCoords().pos
    src   = L_SHOULDER_P.getCoords().pos
    r_dist=numpy.linalg.norm(r_tgt - src)
    h_tgt = h_tgt - src
    av = robot.larm.angleVector()
    av[1] = PI/2*0.951 + math.asin(h_tgt[1]/r_dist)
    robot.larm.angleVector(av)
    r_wrist = L_WRIST_R.getCoords().pos
    av[1] = PI/2*0.951
    robot.larm.angleVector(av)
    r_wrist[2] = 0 ##
    #
    r_neck = NECK_P.getCoords().pos
    r_neck[0] = 0.0#only height
    r_neck[2] = 0.0#
    #
    if varbose:
        print(f'h_ankle : {h_ankle}')
        print(f'r_ankle : {r_ankle}')
        print(f'h_shoulder : {h_shoulder}')
        print(f'r_shoulder : {r_shoulder}')
        print(f'h_wrist : {h_wrist}')
        print(f'r_wrist : {r_wrist}')
        print(f'h_neck : {h_neck}')
        print(f'r_neck : {r_neck}')
    val = 2*numpy.linalg.norm(h_ankle - r_ankle) + numpy.linalg.norm(h_shoulder - r_shoulder) + 2*numpy.linalg.norm(h_wrist - r_wrist) + numpy.linalg.norm(h_neck - r_neck)
    return val

def genParam(param):
    res = numpy.zeros(10, dtype='float32')
    #>res[0] = param[0] #
    #>res[1] = -1.0
    #>res[2] = param[1] #
    #>res[3] = param[2] #
    #>res[4] = param[3] #
    #>res[5] = param[4] #
    #>res[6] = param[5] #
    #>res[7] = param[6] #
    for i in range(len(param)):
        res[i] = param[i]
    return torch.tensor(res.reshape(1, 10), device=smplx_util._device_)

from scipy.optimize import minimize

_default_param_ = None
def initialize_smplx():
    global _default_param_
    _default_param_ = smplx_util.genDefaultParameters()
    models = smplx_util.genModels()

def genOut(param):
    global _default_param_
    betas = genParam(param)
    _default_param_['betas'] = betas
    out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=_default_param_)
    return out

def objective(param, varbose=False):
    out = genOut(param)
    joint_pos = out.joints.detach().cpu().numpy().squeeze()
    return eval_model(joint_pos, varbose=varbose)

def optimize(method="Nelder-Mead", initial=None): ## "Powell"
    #x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0])
    if initial is None:
        x0 = np.zeros(7)
    else:
        x0 = initial
    bounds=[]
    for i in range(len(x0)):
        bounds.append( (-3.0, 3.0) )
    bounds[1] = (-1.5, 1.5)
    res_nm = minimize(objective, x0, method=method, bounds=bounds)
    return res_nm
