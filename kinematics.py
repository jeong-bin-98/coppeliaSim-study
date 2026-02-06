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
        # position을 4x4 matrix의 마지막 열에 할당
        T_desired[:3, 3] = desired_pos
        
        roll, pitch, yaw = desired_rot
        Rx = np.array([[1,              0,               0],
                       [0, math.cos(roll), -math.sin(roll)],
                       [0, math.sin(roll),  math.cos(roll)]])

        Ry = np.array([[ math.cos(pitch), 0, math.sin(pitch)],
                       [0,                1,               0],
                       [-math.sin(pitch), 0, math.cos(pitch)]])
        
        Rz = np.array([[ math.cos(yaw), -math.sin(yaw), 0],
                       [ math.sin(yaw),  math.cos(yaw), 0],
                       [             0,              0, 1]])
        
        R_matrix = np.dot(Rz, np.dot(Ry, Rx))
        # rotation matrix를 3X3을 4X4 matrix의 왼쪽 위에 할당 
        T_desired[:3, :3] = R_matrix
        
        # World -> Base 좌표계 변환
        T_desired = np.dot(self.T_world_to_base, T_desired)

        return T_desired
    
    def analyticSolution(self, T_desired, current_angles=None):
        """
        T_desired: 목표 pose의 4X4 matrix
        Pieper's Solution을 사용하여 joint angle을 계산
        theta1, theta2, theta3, theta4, theta5, theta6을 계산
        이를 list로 반환
        """
        # 1. theta1 계산
        # P5 계산: Target에서 d6만큼 Z축 반대 방향으로 이동
        target_pos = T_desired[:3, 3]
        target_z_vec = T_desired[:3, 2]
        p5 = target_pos - self.dh_d[5] * target_z_vec
        
        x5, y5 = p5[0], p5[1]
        
        self.R_xy = math.sqrt(x5**2 + y5**2)
        
        # theta1 특이점 체크: R_xy = 0
        if self.R_xy < 0.001:
            # 특이점: theta1은 임의의 값 → 0 또는 현재값 유지
            theta1 = current_angles[0] if current_angles else 0.0
        else:
            # theta1 = atan2(y,x) ± acos(d4/R) + π/2
            # Lefty Configuration
            thetaAnal_1_left = math.atan2(y5, x5) + math.acos(self.dh_d[3]/self.R_xy) + math.pi/2
            # Righty Configuration
            thetaAnal_1_right = math.atan2(y5, x5) - math.acos(self.dh_d[3]/self.R_xy) + math.pi/2

            cadidatesAngle = [thetaAnal_1_left, thetaAnal_1_right]
            theta1 = cadidatesAngle[0] # 디폴트값

            if current_angles is not None:
                curr_th1 = current_angles[0]
                diff_left = abs(curr_th1 - cadidatesAngle[0])
                diff_right = abs(curr_th1 - cadidatesAngle[1])
                if diff_left < diff_right:
                    theta1 = cadidatesAngle[0]
                else:
                    theta1 = cadidatesAngle[1]
        
        # 2. theta5
        # theta5 = +-cos⁻¹((pxsin(theta1) - pycos(theta1) - d4) / d6)
        px, py, pz = T_desired[:3, 3]
        cos_th5 = (px*math.sin(theta1) - py*math.cos(theta1) - self.dh_d[3]) / self.dh_d[5]
        cos_th5 = np.clip(cos_th5, -1.0, 1.0)  # 범위 체크
        theta5_up = math.acos(cos_th5)    # Wrist Up
        theta5_down = -math.acos(cos_th5) # Wrist Down

        theta5 = theta5_up  # 디폴트값

        if current_angles is not None:
            curr_th5 = current_angles[4]  # 5번째 관절
            if abs(curr_th5 - theta5_down) < abs(curr_th5 - theta5_up):
                theta5 = theta5_down

        # 3. theta6 계산
        ox, oy = T_desired[0, 1], T_desired[1, 1]
        nx, ny = T_desired[0, 0], T_desired[1, 0]
        
        sin_th5 = math.sin(theta5)
        
        if abs(sin_th5) < 1e-6:
            # 특이점: θ6 결정 불가 → 이전 값 유지 or 0
            theta6 = current_angles[5] if current_angles else 0.0
        else:
            theta6 = math.atan2((-ox*math.sin(theta1) + oy*math.cos(theta1)) / sin_th5, 
                                (nx*math.sin(theta1) - ny*math.cos(theta1)) / sin_th5)
        
        # 4. theta2, theta3, theta4 계산
        # Step 1: T14 = (T01)⁻¹ · T06 · (T45 · T56)⁻¹
        T_01 = self.get_dh_Transform(theta1, self.dh_d[0], self.dh_a[0], self.dh_alpha[0])
        T_45 = self.get_dh_Transform(theta5, self.dh_d[4], self.dh_a[4], self.dh_alpha[4])
        T_56 = self.get_dh_Transform(theta6, self.dh_d[5], self.dh_a[5], self.dh_alpha[5])
        
        T_06 = T_desired  # T06 = Target Pose
        T_01_inv = np.linalg.inv(T_01)
        T_46 = np.dot(T_45, T_56)
        T_46_inv = np.linalg.inv(T_46)
        
        T_14 = np.dot(T_01_inv, np.dot(T_06, T_46_inv))
        
        # Step 2: P14 좌표 추출 (평면 문제: x, y만 사용)
        P_14 = T_14[:3, 3]
        x_14, y_14 = P_14[0], P_14[1]
        
        # Step 3: theta3 계산 (2-Link Planar IK, Cosine Law)
        # UR3 DH에서 a2, a3는 음수이므로 절대값 사용
        a2 = abs(self.dh_a[1])  # Link 2 길이
        a3 = abs(self.dh_a[2])  # Link 3 길이
        
        r_sq = x_14**2 + y_14**2
        cos_th3 = (r_sq - a2**2 - a3**2) / (2 * a2 * a3)
        
        # 범위 체크 (-1 ~ 1)
        cos_th3 = np.clip(cos_th3, -1.0, 1.0)
        
        # abs(a)를 사용하므로 일반적인 기하학 공식 사용 (acos)
        theta3_elbow_up = math.acos(cos_th3)
        theta3_elbow_down = -math.acos(cos_th3)
        
        theta3 = theta3_elbow_up  # 디폴트값
        if current_angles is not None:
            curr_th3 = current_angles[2]
            if abs(curr_th3 - theta3_elbow_down) < abs(curr_th3 - theta3_elbow_up):
                theta3 = theta3_elbow_down
        
        # Step 4: theta2 계산
        # beta = atan2(a3*sin(theta3), a2 + a3*cos(theta3))
        # Y축 반전 불필요 (일반 기하학 공식 사용)
        alpha = math.atan2(y_14, x_14)
        beta = math.atan2(a3 * math.sin(theta3), a2 + a3 * math.cos(theta3))
        theta2 = alpha - beta - math.pi  # 180도 보정
        
        # Step 5: theta4 계산 (theta234 - theta2 - theta3)
        # theta234 = atan2(R_y, R_x) → atan2(T_14[1,0], T_14[0,0])
        theta234 = math.atan2(T_14[1, 0], T_14[0, 0])
        theta4 = theta234 - theta2 - theta3
        
        # FK의 각도 보정 (theta2 - π/2, theta4 - π/2)에 맞추기 위해 역보정 적용
        theta2_corrected = theta2 + math.pi/2
        theta4_corrected = theta4 + math.pi/2
        
        return [theta1, theta2_corrected, theta3, theta4_corrected, theta5, theta6]