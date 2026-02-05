"""
Comprehensive IK Debug - 전체 흐름 디버그
"""
import math
import numpy as np
from kinematics import InverseKinematics

def debug_full_ik():
    ik = InverseKinematics()
    
    # 간단한 테스트: 모든 관절 0인 상태의 FK 위치에서 IK 테스트
    print("=" * 60)
    print("Test: FK(all zeros) -> Get position -> IK -> Compare")
    print("=" * 60)
    
    # FK로 모든 관절 0일 때 위치 구하기
    zero_angles = [0, 0, 0, 0, 0, 0]
    T_fk = ik.ForwardKinematics(zero_angles)
    fk_pos = T_fk[:3, 3]
    print(f"FK(0,0,0,0,0,0) Position (World): [{fk_pos[0]:.4f}, {fk_pos[1]:.4f}, {fk_pos[2]:.4f}]")
    
    # 이 위치로 IK 수행
    T_desired = ik.get_T_desired(fk_pos, np.array([0, 0, 0]))
    print(f"\nT_desired Position (Base): [{T_desired[0,3]:.4f}, {T_desired[1,3]:.4f}, {T_desired[2,3]:.4f}]")
    
    joint_angles = ik.analyticSolution(T_desired)
    print(f"\nIK Result:")
    print(f"  Expected: [0, 0, 0, 0, 0, 0]")
    print(f"  Got:      [{joint_angles[0]:.4f}, {joint_angles[1]:.4f}, {joint_angles[2]:.4f}, {joint_angles[3]:.4f}, {joint_angles[4]:.4f}, {joint_angles[5]:.4f}]")
    
    # IK 결과로 다시 FK
    T_fk2 = ik.ForwardKinematics(joint_angles)
    fk_pos2 = T_fk2[:3, 3]
    print(f"\nFK(IK result) Position (World): [{fk_pos2[0]:.4f}, {fk_pos2[1]:.4f}, {fk_pos2[2]:.4f}]")
    
    error = np.linalg.norm(fk_pos - fk_pos2)
    print(f"\nPosition Error: {error:.6f} m")
    
    print("\n" + "=" * 60)
    print("Coordinate Transformation Check")
    print("=" * 60)
    print(f"\nT_base_to_world (FK uses):")
    print(ik.T_base_to_world)
    print(f"\nT_world_to_base (IK uses):")
    print(ik.T_world_to_base)
    print(f"\nT_base_to_world @ T_world_to_base (should be Identity):")
    print(np.dot(ik.T_base_to_world, ik.T_world_to_base))

if __name__ == "__main__":
    debug_full_ik()
