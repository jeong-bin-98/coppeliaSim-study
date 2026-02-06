"""
IK Test with various FK positions (Round-Trip)
"""
import math
import numpy as np
from kinematics import InverseKinematics

def test_ik_with_fk():
    ik = InverseKinematics()
    
    # 다양한 관절 각도로 테스트
    test_angles_list = [
        [0.5, 0.3, -0.5, 0.2, 0.4, 0.1],    # 일반적인 자세
        [1.0, -0.5, 0.5, -0.3, 0.6, -0.2],  # 다른 자세
        [0.0, -1.0, 0.5, -0.5, 0.0, 0.0],   # 팔 구부린 자세
    ]
    
    print("=" * 70)
    print("IK-FK Round-Trip Test: FK(angles) -> position -> IK -> FK -> compare")
    print("=" * 70)
    
    for i, test_angles in enumerate(test_angles_list):
        print(f"\n--- Test Case {i+1} ---")
        print(f"Original Angles: {[f'{a:.3f}' for a in test_angles]}")
        
        # FK로 위치 구하기
        T_fk = ik.ForwardKinematics(test_angles)
        fk_pos = T_fk[:3, 3]
        
        # FK의 회전행렬에서 RPY 추출
        print(f"FK Position (World): [{fk_pos[0]:.4f}, {fk_pos[1]:.4f}, {fk_pos[2]:.4f}]")
        
        # 이 위치로 IK 수행 (orientation은 FK 결과 사용)
        T_desired = np.eye(4)
        T_desired[:3, :3] = T_fk[:3, :3]
        T_desired[:3, 3] = fk_pos
        
        # World -> Base 변환 적용
        T_desired_base = np.dot(ik.T_world_to_base, T_desired)
        
        # current_angles 힌트 제공
        ik_angles = ik.analyticSolution(T_desired_base, current_angles=test_angles)
        print(f"IK Result:        {[f'{a:.3f}' for a in ik_angles]}")
        
        # IK 결과로 FK
        T_fk2 = ik.ForwardKinematics(ik_angles)
        fk_pos2 = T_fk2[:3, 3]
        print(f"FK(IK) Position:  [{fk_pos2[0]:.4f}, {fk_pos2[1]:.4f}, {fk_pos2[2]:.4f}]")
        
        # 오차 계산
        pos_error = np.linalg.norm(fk_pos - fk_pos2)
        print(f"Position Error: {pos_error:.6f} m")
        
        # 각도 오차 계산
        angle_diffs = np.abs(np.array(test_angles) - np.array(ik_angles))
        max_angle_error = np.max(angle_diffs)
        print(f"Max Angle Error: {max_angle_error:.6f} rad")
        
        if pos_error < 0.01 and max_angle_error < 0.01:
            print("[PASS]")
        else:
            print("[FAIL]")
    
    print("\n" + "=" * 70)

if __name__ == "__main__":
    test_ik_with_fk()
