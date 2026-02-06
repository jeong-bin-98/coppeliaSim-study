"""
IK-FK Verification Test - Non-Singularity Coordinates
특이점을 피하기 위해 Orientation을 조정한 테스트
"""
import numpy as np
from kinematics import InverseKinematics

def test_ik_fk():
    ik = InverseKinematics()
    
    # 테스트 케이스: 특이점 피하기 위해 Orientation 조정
    # RPY가 0이 아니면 손목이 기울어져 theta5 != pi
    test_cases = [
        # (position [x, y, z], orientation [roll, pitch, yaw])
        ([0.2, 0.0, 0.3], [0, -1.57, 0]),     # 손목 아래 방향
        ([0.15, 0.15, 0.25], [0, -1.0, 0]),   # 중간 기울기
        ([0.0, 0.25, 0.35], [0, -0.5, 1.57]), # 다른 방향
    ]
    
    print("=" * 60)
    print("IK-FK Verification Test (Non-Singularity)")
    print("=" * 60)
    
    for i, (pos, rot) in enumerate(test_cases):
        print(f"\n--- Test Case {i+1} ---")
        print(f"Target Position: {pos}")
        print(f"Target Orientation (RPY): {rot}")
        
        # Step 1: Get T_desired
        T_desired = ik.get_T_desired(np.array(pos), np.array(rot))
        print(f"\nT_desired (in Base frame):")
        print(f"  Position: [{T_desired[0,3]:.4f}, {T_desired[1,3]:.4f}, {T_desired[2,3]:.4f}]")
        
        # Step 2: Run IK
        try:
            joint_angles = ik.analyticSolution(T_desired)
            print(f"\nIK Result (Joint Angles in rad):")
            print(f"  th1={joint_angles[0]:.4f}, th2={joint_angles[1]:.4f}, th3={joint_angles[2]:.4f}")
            print(f"  th4={joint_angles[3]:.4f}, th5={joint_angles[4]:.4f}, th6={joint_angles[5]:.4f}")
            
            # theta5 확인
            import math
            if abs(joint_angles[4] - math.pi) < 0.01:
                print("  [WARNING] th5 ~ pi (singularity!)")
            else:
                print("  [OK] th5 not at singularity")
            
            # Step 3: Run FK
            T_fk = ik.ForwardKinematics(joint_angles)
            fk_pos = T_fk[:3, 3]
            print(f"\nFK Result (Position in World frame):")
            print(f"  [{fk_pos[0]:.4f}, {fk_pos[1]:.4f}, {fk_pos[2]:.4f}]")
            
            # Step 4: Compare
            error = np.linalg.norm(np.array(pos) - fk_pos)
            print(f"\n=> Position Error: {error:.6f} m")
            if error < 0.01:
                print("   [PASS] (error < 1cm)")
            elif error < 0.05:
                print("   [CLOSE] (error < 5cm)")
            else:
                print("   [FAIL] (error >= 5cm)")
                
        except Exception as e:
            print(f"\n[Error] {e}")
            import traceback
            traceback.print_exc()
    
    print("\n" + "=" * 60)

if __name__ == "__main__":
    test_ik_fk()
