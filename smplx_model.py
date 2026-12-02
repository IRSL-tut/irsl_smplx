import os
#exec(open('/choreonoid_ws/install/share/irsl_choreonoid/sample/irsl_import.py').read())
from cnoid.IRSLCoords import coordinates
from irsl_choreonoid.cnoid_util import fv ## for npa
import irsl_choreonoid.robot_util as ru
import irsl_choreonoid.cnoid_util as iu

class SMPLX(ru.ImportedRobotModel):
    def __init__(self, robot=None, item=True, world=False, **kwargs):
        super().__init__(robot=robot, item=item, world=world, **kwargs)

    def _init_ending(self, **kwargs): ## override
        self.registerEndEffector('larm', ## end-effector
                                 'l_left_wrist_z',
                                 tip_link_to_eef=coordinates(fv(0.08, 0, 0)),
                                 joint_list = [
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
                                 ] )
        self.registerEndEffector('rarm', ## end-effector
                                 'l_right_wrist_z',
                                 tip_link_to_eef=coordinates(fv(-0.08, 0, 0), fv(0, 0, 1, 0)),
                                 joint_list = [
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
                                 ] )
        self.registerEndEffector('lleg', ## end-effector
                                 'l_left_ankle_z',
                                 tip_link_to_eef=coordinates(fv(0, -0.09, 0)),
                                 joint_list = [
                                     'j_left_hip_x',
                                     'j_left_hip_y',
                                     'j_left_hip_z',
                                     'j_left_knee_x',
                                     'j_left_knee_y',
                                     'j_left_knee_z',
                                     'j_left_ankle_x',
                                     'j_left_ankle_y',
                                     'j_left_ankle_z',
                                 ] )
        self.registerEndEffector('rleg', ## end-effector
                                 'l_right_ankle_z',
                                 tip_link_to_eef=coordinates(fv(0, -0.09, 0)),
                                 joint_list = [
                                     'j_right_hip_x',
                                     'j_right_hip_y',
                                     'j_right_hip_z',
                                     'j_right_knee_x',
                                     'j_right_knee_y',
                                     'j_right_knee_z',
                                     'j_right_ankle_x',
                                     'j_right_ankle_y',
                                     'j_right_ankle_z',
                                 ] )
        self.registerEndEffector('torso', ## end-effector
                                 'l_spine3_z',
                                 tip_link_to_eef=coordinates(fv(0, -0.09, 0)),
                                 joint_list = [
                                     'j_spine1_x',
                                     'j_spine1_y',
                                     'j_spine1_z',
                                     'j_spine2_x',
                                     'j_spine2_y',
                                     'j_spine2_z',
                                     'j_spine3_x',
                                     'j_spine3_y',
                                     'j_spine3_z',
                                 ] )
        self.registerEndEffector('head', ## end-effector
                                 'l_head_z',
                                 tip_link_to_eef=coordinates(fv(0, -0.09, 0)),
                                 joint_list = [
                                     'j_neck_x',
                                     'j_neck_y',
                                     'j_neck_z',
                                     'j_head_x',
                                     'j_head_y',
                                     'j_head_z',
                                 ] )


### settings of model_file
SMPLX.model_file = f'{os.path.dirname(__file__)}/smplx_HRP4C.body'

### robot_class:
robot_class = SMPLX

### makeRobot(robot=None, **kwargs):
def makeRobot(robot=None, item=True, world=True, **kwargs):
    return robot_class(robot, item=item, world=world, **kwargs)
