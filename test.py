
import smplx_util

param = smplx_util.genDefaultParameters()
models = smplx_util.genModels()

param['betas'][0][3] = 2.0
param['betas'][0][3] = -2.0

param['betas'][0][3] = 0
param['betas'][0][2] = 4.0
param['betas'][0][2] = -4.0

out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)

di = DrawInterface()

out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)
mesh.translate(fv(-1.4, 0, 0))
di.addObject(mesh)


for idx in range(8):
    param['betas'][0][idx] = 3.0
    out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
    mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)
    mesh.translate(fv(1.4*idx, 0, 0))
    di.addObject(mesh)
    param['betas'][0][idx] = 0.0

from irsl_robots.hrp4c_model import HRP4C

./docker/irsl_docker_irsl_system/run.sh --no-gpu -w $(pwd) --image smplx
source /irsl_venv/bin/activate
source venv/bin/activate

##
def objective(param):
    <比較>

import numpy as np
from scipy.optimize import minimize

# 例: 2変数関数の最小化（勾配の定義は不要）
def objective(x):
    return (x[0] - 1.5) ** 2 + (x[1] + 2.0) ** 2 + 3.0

x0 = np.array([0.0, 0.0])

res_nm = minimize(objective, x0, method="Nelder-Mead")
res_pw = minimize(objective, x0, method="Powell")

print("Nelder-Mead:", res_nm.x, "最小値:", res_nm.fun)
print("Powell:     ", res_pw.x, "最小値:", res_pw.fun)
##

import smplx_util

param = smplx_util.genDefaultParameters()
models = smplx_util.genModels()

out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)

di = DrawInterface()

joint_pos = out.joints.detach().cpu().numpy().squeeze()

from irsl_robots.hrp4c_model import HRP4C

robot=HRP4C()
cds = coordinates(fv(0.5, 0.5, 0.5, -0.5))
robot.rootCoords(cds)
robot.larm.angleVector(fv(0,  PI/2, 0, 0, 0, 0))
robot.rarm.angleVector(fv(0, -PI/2, 0, 0, 0, 0))

L_ANKLE_R = robot.link('L_ANKLE_R')
# R_ANKLE_R = robot.link('R_ANKLE_R')

L_HIP_Y = robot.link('L_HIP_Y')
# R_HIP_Y = robot.link('R_HIP_Y')

L_SHOULDER_P = robot.link('L_SHOULDER_P')
#R_SHOULDER_P = robot.link('L_SHOULDER_P')
L_WRIST_R = robot.link('L_WRIST_R')
#R_WRIST_R = robot.link('L_WRIST_R')

CHEST_P = robot.link('CHEST_P').getCoords()
NECK_P  = robot.link('NECK_P').getCoords()


h_hip = smplx_util.getHip(joint_pos)
h_hip[1] = 0.0
cds.locate(h_hip, coordinates.wrt.world)
robot.rootCoords(cds)

#smplx_util.getKnee(joint_pos)
h_ankle = smplx_util.getAnkle(joint_pos)
h_ankle[1] = 0.0
#smplx_util.getCollar(joint_pos)
h_shoulder = smplx_util.getShoulder(joint_pos)
#smplx_util.getElbow(joint_pos)
h_wrist = smplx_util.getWrist(joint_pos)
h_neck = (smplx_util.getNeck(joint_pos) + smplx_util.getHead(joint_pos))*0.5
h_neck[1] = 0.0

r_ankle = L_ANKLE_R.getCoords().pos
r_ankle[1] = 0.0

r_shoulder = L_SHOULDER_P.getCoords().pos
r_wrist = L_WRIST_P.getCoords().pos

r_neck = NECK_P.getCoords().pos

val = numpy.linalg.norm(h_ankle - r_ankle) + numpy.linalg.norm(h_shoulder - r_shoulder) + numpy.linalg.norm(h_wrist - r_wrist) + numpy.linalg.norm(h_neck - r_neck)


import opt_hrp4c
import smplx_util
param = smplx_util.genDefaultParameters()
models = smplx_util.genModels()
out = smplx_util.getOutput(smplx_util.m_neutral_flat, params=param)
mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)
xodi = DrawInterface()
joint_pos = out.joints.detach().cpu().numpy().squeeze()

opt_hrp4c.eval_model(joint_pos)

param['betas'] = genParam([1, 1, 1, 1, 1])

import numpy
import opt_hrp4c
import smplx_util
opt_hrp4c.initialize_smplx()
# opt_hrp4c._default_param_
res = opt_hrp4c.optimize()
res = opt_hrp4c.optimize(method="Powell")





out = opt_hrp4c.genOut(numpy.zeros(10))
numpy.zeros(10))
opt_hrp4c.objective(res.x)
out = opt_hrp4c.genOut(res.x)
mesh = smplx_util.makeBodyShape(smplx_util.m_neutral_flat, out)
# di = DrawInterface()
di.addObject(mesh)
p = [ -0.97751829,   2.29036441,  -1.38046875,  -4.18128047,
  -2.06038008,   1.51455291,   0.06910285, -10.99251433,
  1.7005244 ,  -1.30621959]

h_tgt = smplx_util.getAnkle(joint_pos)
r_tgt = opt_hrp4c.robot.link('L_ANKLE_R').getCoords().pos
src=opt_hrp4c.robot.link('L_HIP_Y').getCoords().pos

import math

h_diff=h_tgt - src
r_diff=r_tgt - src
h_dist=numpy.linalg.norm(h_tgt - src)
r_dist=numpy.linalg.norm(r_tgt - src)

math.asin(h_diff[2]/h_dist)
math.asin(r_diff[2]/r_dist)

av[2] = math.asin(h_diff[2]/h_dist)
av[1] = math.asin(h_diff[0]/h_dist) - math.asin(r_diff[0]/r_dist)

h_tgt = smplx_util.getWrist(joint_pos)
r_tgt = opt_hrp4c.robot.link('L_WRIST_R').getCoords().pos
src = opt_hrp4c.robot.link('L_SHOULDER_P').getCoords().pos
r_dist=numpy.linalg.norm(r_tgt - src)
h_tgt = h_tgt - src

math.asin(h_tgt[1]/r_dist)
math.asin(h_tgt[2]/r_dist)

av = opt_hrp4c.robot.larm.angleVector()
av[0] = 0
av[1] = PI/2*0.951 + math.asin(h_tgt[1]/r_dist)
av[2] = 0

math.asin(r_tgt[2]/r_dist)

import smplx_util
import generate_cnoid_model

model = smplx_util.genModel()
params = smplx_util.genDefaultParameters()

betas = [-1.00949326,  1.48487373, -1.78564599, -1.2406971,  2.99999161,  -2.07328169,  2.9974273 ]
tmp = params['betas'][0]
for idx, b in enumerate(betas):
    tmp[idx] = b
out = smplx_util.getOutput(model, params=params)
joint_pos = out.joints.detach().cpu().numpy().squeeze()

lst = generate_cnoid_model.generate_list(joint_pos)
generate_cnoid_model.generate_robot_from_list(lst, fileName='/tmp/smplx_HRP4C.body', name='smplx_HRP4C')


robot = RobotModel.loadModelItem('smplx_HRP4C.body')

from irsl_robots.hrp4c_model import HRP4C

# trans 'smplx->hrp4c'
trs = coordinates(fv(-0.00329076, -0.086509, 0.000206217), fv(0.5, 0.5, 0.5, -0.5))

links robot
 'pelvis',
 'left_hip',
 'l_left_hip_y',
 'l_left_hip_z',
 'left_knee',
 'l_left_knee_y',
 'l_left_knee_z',
 'left_ankle',
 'l_left_ankle_y',
 'l_left_ankle_z',
 'left_foot',
 'l_left_foot_y',
 'l_left_foot_z',
 'right_hip',
 'l_right_hip_y',
 'l_right_hip_z',
 'right_knee',
 'l_right_knee_y',
 'l_right_knee_z',
 'right_ankle',
 'l_right_ankle_y',
 'l_right_ankle_z',
 'right_foot',
 'l_right_foot_y',
 'l_right_foot_z',
 'spine1',
 'l_spine1_y',
 'l_spine1_z',
 'spine2',
 'l_spine2_y',
 'l_spine2_z',
 'spine3',
 'l_spine3_y',
 'l_spine3_z',
 'neck',
 'l_neck_y',
 'l_neck_z',
 'head',
 'l_head_y',
 'l_head_z',
 'jaw',
 'l_jaw_y',
 'l_jaw_z',
 'left_eye_smplhf',
 'l_left_eye_smplhf_y',
 'l_left_eye_smplhf_z',
 'right_eye_smplhf',
 'l_right_eye_smplhf_y',
 'l_right_eye_smplhf_z',
 'left_collar',
 'l_left_collar_y',
 'l_left_collar_z',
 'left_shoulder',
 'l_left_shoulder_y',
 'l_left_shoulder_z',
 'left_elbow',
 'l_left_elbow_y',
 'l_left_elbow_z',
 'left_wrist',
 'l_left_wrist_y',
 'l_left_wrist_z',

##
'l_left_wrist_z'
fv(0.08, 0, 0)

'l_riht_wrist_z'
fv(-0.08, 0, 0)
fv(0, 0, 1, 0)

 'j_left_foot_x',
 'j_left_foot_y',
 'j_left_foot_z',
 'j_right_foot_x',
 'j_right_foot_y',
 'j_right_foot_z',

 'j_left_hip_x',
 'j_left_hip_y',
 'j_left_hip_z',
 'j_left_knee_x',
 'j_left_knee_y',
 'j_left_knee_z',
 'j_left_ankle_x',
 'j_left_ankle_y',
 'j_left_ankle_z',

 'j_right_hip_x',
 'j_right_hip_y',
 'j_right_hip_z',
 'j_right_knee_x',
 'j_right_knee_y',
 'j_right_knee_z',
 'j_right_ankle_x',
 'j_right_ankle_y',
 'j_right_ankle_z',

 'j_spine1_x',
 'j_spine1_y',
 'j_spine1_z',
 'j_spine2_x',
 'j_spine2_y',
 'j_spine2_z',
 'j_spine3_x',
 'j_spine3_y',
 'j_spine3_z',



 'j_left_collar_x',
 'j_left_collar_y',
 'j_left_collar_z',
 'j_left_shoulder_x',
 'j_left_shoulder_y',
 'j_left_shoulder_z',
 'j_left_elbow_x',
 'j_left_elbow_y',
 'j_left_elbow_z',
 'j_left_wrist_x',
 'j_left_wrist_y',
 'j_left_wrist_z',

 'j_right_collar_x',
 'j_right_collar_y',
 'j_right_collar_z',
 'j_right_shoulder_x',
 'j_right_shoulder_y',
 'j_right_shoulder_z',
 'j_right_elbow_x',
 'j_right_elbow_y',
 'j_right_elbow_z',
 'j_right_wrist_x',
 'j_right_wrist_y',
 'j_right_wrist_z',
