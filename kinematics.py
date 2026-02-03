import os
import math
import time
import numpy as np
import sim
import simConst
from dotenv import load_dotenv


load_dotenv()


class HT_matrix:
    def __init__(self):
        self.dh_d     = self.parse_dh_param(os.getenv("DH_D"))
        self.dh_a     = self.parse_dh_param(os.getenv("DH_A"))
        self.dh_alpha = self.parse_dh_param(os.getenv("DH_ALPHA"))
        
        self.T_base_to_world = np.array([[ 0,  1,  0,  0],  # Base의 X가 World의 Y가 됨
                                         [-1,  0,  0,  0],  # Base의 Y가 World의 -X가 됨
                                         [ 0,  0,  1,  0],  # Z는 그대로
                                         [ 0,  0,  0,  1]])   # -90도 회전

    def parse_dh_param(self, env_str):
        if not env_str: return [0]*6
        safe_env_str = env_str.replace('pi', str(math.pi))
        try:
            return [float(eval(item)) for item in safe_env_str.split(',')]
        except Exception as e:
            print(f"DH Parameter Parsing Error: {e}")
            return [0]*6

    def get_dh_Transform(self, theta, d, a, alpha):
        return np.array([
            [math.cos(theta), -math.sin(theta)*math.cos(alpha),  math.sin(theta)*math.sin(alpha), a*math.cos(theta)],
            [math.sin(theta),  math.cos(theta)*math.cos(alpha), -math.cos(theta)*math.sin(alpha), a*math.sin(theta)],
            [0,                math.sin(alpha),                  math.cos(alpha),                 d],
            [0,                0,                                0,                               1]
        ])

    def ForwardKinematics(self, joint_angles):
        # 각도 보정
        theta = [
            joint_angles[0],
            joint_angles[1] - math.pi/2, 
            joint_angles[2],
            joint_angles[3] - math.pi/2,
            joint_angles[4],
            joint_angles[5]
        ]

        T_final = np.eye(4)
        for i in range(6):
            T_i = self.get_dh_Transform(theta[i], self.dh_d[i], self.dh_a[i], self.dh_alpha[i])
            T_final = np.dot(T_final, T_i)
            
        # World 좌표계 변환 적용
        self.T06 = np.dot(self.T_base_to_world, T_final)
        return self.T06
    
    def get_position(self):
        return self.T06[:3, 3]

class InverseKinematics(HT_matrix):
    def __init__(self):
        super().__init__()
        # world to base 좌표계 변환
        self.T_world_to_base = np.array([[ 0, -1,  0,  0],  # World의 X가 Base의 -Y가 됨
                                         [ 1,  0,  0,  0],  # World의 Y가 Base의 X가 됨
                                         [ 0,  0,  1,  0],  # Z는 그대로
                                         [ 0,  0,  0,  1]])   # 90도 회전
            
    def get_T_desired(self, desired_pos, desired_rot):
        """ 
        desired_pos: 3개의 position (x, y, z), desired_rot: 3개의 rotation (roll, pitch, yaw)
        입력받은 원하는 pose를 world 좌표계로 변환하고
        이를 4X4 matrix로 반환
        """
        T_desired = np.eye(4)
        T_desired[:3, 3] = desired_pos
        
        roll, pitch, yaw = desired_rot
        Rx = np.array([1,              0,               0],
                      [0, math.cos(roll), -math.sin(roll)],
                      [0, math.sin(roll),  math.cos(roll)])

        Ry = np.array([ math.cos(pitch), 0, math.sin(pitch)],
                      [0,                1,               0],
                      [-math.sin(pitch), 0, math.cos(pitch)])
        
        Rz = np.array([ math.cos(yaw), -math.sin(yaw), 0],
                      [ math.sin(yaw),  math.cos(yaw), 0],
                      [             0,              0, 1])
        
        R_matrix = np.dot(Rz, np.dot(Ry, Rx))
        T_desired[:3, :3] = R_matrix

        return T_desired
    
    def analyticSolution(self, T_desired):
        """
        T_desired: 목표 pose의 4X4 matrix
        Pieper's Solution을 사용하여 joint angle을 계산
        theta1, theta2, theta3, theta4, theta5, theta6을 계산
        이를 list로 반환
        """
        self.R_xy = math.sqrt(T_desired[0,3]**2 + T_desired[1,3]**2)
        # Lefty Configuration
        thetaAnal_1_left = math.atan2(T_desired[1,3], T_desired[0,3]) + math.asin(self.dh_d[3]/self.R_xy) + math.pi
        # Righty Configuration
        thetaAnal_1_right = math.atan2(T_desired[1,3], T_desired[0,3]) - math.asin(self.dh_d[3]/self.R_xy)

        # 할 것: left랑 right 가장 적게 움직이는 쪽으로 선택하는 거 만들기
        
        

        
        