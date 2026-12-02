import torch
import smplx
import numpy
from smplx.joint_names import JOINT_NAMES
# scipy
from scipy.spatial.transform import Rotation as R
# irsl
import irsl_choreonoid.make_shapes as mkshapes
#
# source venv/bin/activate
# exec(open('/choreonoid_ws/install/share/irsl_choreonoid/sample/irsl_import.py').read())
# exec(open('simplx_util.py').read())
#

_device_ = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

def genModel(gender='neutral', flat_hand_mean=True, device=_device_):
    model = smplx.create(
        model_path='models',  # モデルファイルが置かれているディレクトリ
        model_type='smplx',   # 'smpl', 'smplh', 'smplx', 'mano', 'flame' から選択
        gender=gender,        # 'neutral', 'male', 'female'
        num_betas=10,             # 体型パラメータの次元
        num_expression_coeffs=10, # 表情パラメータの次元
        use_face_contour=False,
        use_pca=False,      # without hand-pca
        flat_hand_mean=flat_hand_mean,# default-pose: flat-hand
        ext='npz'                # 'npz' または 'pkl'
    ).to(device)
    return model

def genModels():
    global m_neutral_flat, m_neutral_mean, m_male_flat, m_male_mean, m_female_flat, m_female_mean
    m_neutral_flat = genModel(gender='neutral', flat_hand_mean=True)
    m_neutral_mean = genModel(gender='neutral', flat_hand_mean=False)
    m_male_flat = genModel(gender='male', flat_hand_mean=True)
    m_male_mean = genModel(gender='male', flat_hand_mean=False)
    m_female_flat = genModel(gender='female', flat_hand_mean=True)
    m_female_mean = genModel(gender='female', flat_hand_mean=False)
    return m_neutral_flat, m_neutral_mean, m_male_flat, m_male_mean, m_female_flat, m_female_mean

def genInitialJoints(model, device=_device_):
    batch_size = 1
    betas      = torch.zeros([batch_size, 10], device=device)    # 体型パラメータ
    body_pose  = torch.zeros([batch_size, 21, 3], device=device) # 身体の関節回転 (軸角表現)
    expression = torch.randn([batch_size, 10], device=device)    # 表情
    global_orient = torch.zeros([batch_size, 3], device=device) # 全体の向き
    transl        = torch.zeros([batch_size, 3], device=device) # 平行移動量
    output = model(
        betas=betas,
        body_pose=body_pose,
        expression=expression,
        global_orient=global_orient,
        transl=transl,
        return_full_pose=True, # full_pose
        return_verts=False,    # 頂点座標を計算するために True にする
    )
    return output.joints.detach().cpu().numpy().squeeze()

def genDefaultParameters(batch_size=1, device=_device_, returnMap=True):
    global _betas, _expression, _b_pose, _g_rotation, _g_translation, _right_hand, _left_hand
    _betas      = torch.zeros([batch_size, 10], device=device)    # 体型パラメータ
    _expression = torch.randn([batch_size, 10], device=device)    # 表情
    ##
    _b_pose        = torch.zeros([batch_size, 21, 3], device=device) # 身体の関節回転 (軸角表現)
    _g_rotation    = torch.zeros([batch_size, 3], device=device) # 全体の向き
    _g_translation = torch.zeros([batch_size, 3], device=device) # 平行移動量
    #
    _right_hand_pose = torch.zeros([batch_size, 15, 3], device=device) # 
    _left_hand_pose  = torch.zeros([batch_size, 15, 3], device=device) #
    if returnMap:
        return {'betas': _betas,
                'expression': _expression,
                'body_pose': _b_pose,
                'global_orient': _g_rotation,
                'transl': _g_translation,
                'right_hand_pose': _right_hand_pose,
                'left_hand_pose': _left_hand_pose
                }
    return _betas, _expression, _b_pose, _g_rotation, _g_translation, _right_hand_pose, _left_hand_pose

def getOutput(model, params=None, return_full_pose=True, return_verts=True):
    if params is None:
        output = model(
            betas=_betas,
            expression=_expression,
            #
            body_pose=_b_pose,
            global_orient=_g_rotation,
            transl=_g_translation,
            #
            right_hand_pose=_right_hand_pose,
            left_hand_pose=_left_hand_pose,
            return_full_pose=return_full_pose, # full_pose
            return_verts=return_verts,  # 頂点座標を計算するために True にする
        )
    else:
        output = model(return_full_pose=return_full_pose, # full_pose
                       return_verts=return_verts,  # 頂点座標を計算するために True にする
                       **params)
    return output

def makeBodyShape(model, output, **kwargs):
    vertices = output.vertices.detach().cpu().numpy().squeeze()
    indices = model.faces.reshape(-1)
    return mkshapes.makeTriangles(vertices, indices)

def drawBodyShape(model, output, di, clear=True, **kwargs):
    res=makeBodyShape(model, output, **kwargs)
    if clear:
        di.clear()
    di.addObject(res)
    return res

def _setFullPose(robot, full_pose, st, ed, flush=False):
    for idx in range(st, ed):
        rot = R.from_rotvec(full_pose[idx])
        # 大文字 'XYZ' で直列関節（内因性回転）を指定
        theta_x, theta_y, theta_z = rot.as_euler("XYZ")
        base_i = 3*(idx - 1)
        robot.robot.joint(base_i + 0).q = theta_x
        robot.robot.joint(base_i + 1).q = theta_y
        robot.robot.joint(base_i + 2).q = theta_z
        if flush:
            robot.flush()

def setBodyAngles(robot, full_pose, flush=False):
    return _setFullPose(robot, full_pose, 1, 22, flush=flush)
def seRightHand(robot, full_pose, flush=False):
    return _setFullPose(robot, full_pose, 25, 40, flush=flush)
def setLeftHand(robot, full_pose, flush=False):
    return _setFullPose(robot, full_pose, 40, 55, flush=flush)

def _getAngles(robot, st, ed):
    res = np.zeros((ed - st, 3), dtype='float32')
    for idx in range(st, ed):
        base_i = idx*3
        angles = [robot.robot.joint(base_i+0).q,
                  robot.robot.joint(base_i+1).q,
                  robot.robot.joint(base_i+2).q ]
        rot = R.from_euler("XYZ", angles)
        res[idx-st, :] = rot.as_rotvec()
    return res

def getBodyAngles(robot):
    return _getAngles(robot, 0, 21)
def getRightHand(robot):
    return _getAngles(robot, 24, 39)
def getLeftHand(robot):
    return _getAngles(robot, 39, 54)

#>0: pelvis
#>1: left_hip
#>2: right_hip
#>3: spine1
#>4: left_knee
#>5: right_knee
#>6: spine2
#>7: left_ankle
#>8: right_ankle
#>9: spine3
#>10: left_foot
#>11: right_foot
#>12: neck
#>13: left_collar
#>14: right_collar
#>15: head
#>16: left_shoulder
#>17: right_shoulder
#>18: left_elbow
#>19: right_elbow
#>20: left_wrist
#>21: right_wrist
#>22: jaw
#>23: left_eye_smplhf
#>24: right_eye_smplhf
#>25: left_index1
#>26: left_index2
#>27: left_index3
#>28: left_middle1
#>29: left_middle2
#>30: left_middle3
#>31: left_pinky1
#>32: left_pinky2
#>33: left_pinky3
#>34: left_ring1
#>35: left_ring2
#>36: left_ring3
#>37: left_thumb1
#>38: left_thumb2
#>39: left_thumb3
#>40: right_index1
#>41: right_index2
#>42: right_index3
#>43: right_middle1
#>44: right_middle2
#>45: right_middle3
#>46: right_pinky1
#>47: right_pinky2
#>48: right_pinky3
#>49: right_ring1
#>50: right_ring2
#>51: right_ring3
#>52: right_thumb1
#>53: right_thumb2
#>54: right_thumb3

_x_inv_ = numpy.array([-1., 1., 1.], dtype='float32')
def getHip(joint_pos):
    return (joint_pos[1] + joint_pos[2] * _x_inv_)*0.5
def getKnee(joint_pos):
    return (joint_pos[4] + joint_pos[5] * _x_inv_)*0.5
def getAnkle(joint_pos):
    return (joint_pos[7] + joint_pos[8] * _x_inv_)*0.5
def getCollar(joint_pos):
    return (joint_pos[13] + joint_pos[14] * _x_inv_)*0.5
def getShoulder(joint_pos):
    return (joint_pos[16] + joint_pos[17] * _x_inv_)*0.5
def getElbow(joint_pos):
    return (joint_pos[18] + joint_pos[19] * _x_inv_)*0.5
def getWrist(joint_pos):
    return (joint_pos[20] + joint_pos[21] * _x_inv_)*0.5

def getNeck(joint_pos):
    return joint_pos[12]
def getHead(joint_pos):
    return joint_pos[15]
#>1: left_hip
#>4: left_knee
#>7: left_ankle
#>10: left_foot (toe)

#>13: left_collar
#>16: left_shoulder
#>18: left_elbow
#>20: left_wrist

#>3: spine1
#>6: spine2
#>9: spine3

#>12: neck
#>15: head
