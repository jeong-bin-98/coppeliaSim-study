"""
FK Coordinate Test
T_base_to_world와 각도 보정 없이 순수 DH 좌표 확인
"""
import math
import numpy as np
import os
from dotenv import load_dotenv

load_dotenv()

def parse_dh_param(env_str):
    if not env_str: return [0]*6
    safe_env_str = env_str.replace('pi', str(math.pi))
    return [float(eval(item)) for item in safe_env_str.split(',')]

dh_d = parse_dh_param(os.getenv("DH_D"))
dh_a = parse_dh_param(os.getenv("DH_A"))
dh_alpha = parse_dh_param(os.getenv("DH_ALPHA"))

def get_dh_Transform(theta, d, a, alpha):
    return np.array([
        [math.cos(theta), -math.sin(theta)*math.cos(alpha),  math.sin(theta)*math.sin(alpha), a*math.cos(theta)],
        [math.sin(theta),  math.cos(theta)*math.cos(alpha), -math.cos(theta)*math.sin(alpha), a*math.sin(theta)],
        [0,                math.sin(alpha),                  math.cos(alpha),                 d],
        [0,                0,                                0,                               1]
    ])

def FK_pure(joint_angles):
    """순수 DH FK - 좌표 변환/각도 보정 없음"""
    T_final = np.eye(4)
    for i in range(6):
        T_i = get_dh_Transform(joint_angles[i], dh_d[i], dh_a[i], dh_alpha[i])
        T_final = np.dot(T_final, T_i)
    return T_final

def FK_with_correction(joint_angles):
    """각도 보정만 적용 (T_base_to_world 없음)"""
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
        T_i = get_dh_Transform(theta[i], dh_d[i], dh_a[i], dh_alpha[i])
        T_final = np.dot(T_final, T_i)
    return T_final

def FK_full(joint_angles):
    """전체 FK (각도 보정 + T_base_to_world)"""
    T_base_to_world = np.array([
        [ 0,  1,  0,  0],
        [-1,  0,  0,  0],
        [ 0,  0,  1,  0],
        [ 0,  0,  0,  1]
    ])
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
        T_i = get_dh_Transform(theta[i], dh_d[i], dh_a[i], dh_alpha[i])
        T_final = np.dot(T_final, T_i)
    return np.dot(T_base_to_world, T_final)

# 테스트: 모든 관절 0도
print("DH Parameters:")
print(f"  d = {dh_d}")
print(f"  a = {dh_a}")
print(f"  alpha = {dh_alpha}")
print()

test_angles = [0, 0, 0, 0, 0, 0]
print(f"Joint Angles (rad): {test_angles}")
print()

print("1. FK_pure (보정 없음):")
T1 = FK_pure(test_angles)
print(f"   Position: [{T1[0,3]:.4f}, {T1[1,3]:.4f}, {T1[2,3]:.4f}]")

print("\n2. FK_with_correction (각도 보정만):")
T2 = FK_with_correction(test_angles)
print(f"   Position: [{T2[0,3]:.4f}, {T2[1,3]:.4f}, {T2[2,3]:.4f}]")

print("\n3. FK_full (각도 보정 + T_base_to_world):")
T3 = FK_full(test_angles)
print(f"   Position: [{T3[0,3]:.4f}, {T3[1,3]:.4f}, {T3[2,3]:.4f}]")

print("\n" + "="*50)
print("순수 DH FK일 때 Z축 방향으로 팔이 펴지는지 확인")
print("="*50)
