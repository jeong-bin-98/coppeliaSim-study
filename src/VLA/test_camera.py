"""
카메라 이미지 캡처 테스트
CoppeliaSim Vision Sensor에서 이미지를 가져와 저장
"""
import time
import cv2
import sim
import simConst
from coppeliasim_client import Coppeliasim_client

def main():
    
    # 1. CoppeliaSim 연결
    client = Coppeliasim_client()
    if not client.check_connection():
        return
    
    # 2. 핸들 초기화
    client.initialize_handles()
    
    # 3. 시뮬레이션 시작
    sim.simxStartSimulation(client.client_id, simConst.simx_opmode_blocking)
    print(">> Simulation Started")
    
    time.sleep(1)  # 시뮬레이션 안정화 대기
    
    # 4. 이미지 캡처
    print(">> 이미지 캡처 중...")
    success, image = client.capture_image()
    
    if success and image is not None:
        # BGR로 변환 (OpenCV는 BGR 사용)
        image_bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        
        # 이미지 저장
        filename = "captured_image.png"
        cv2.imwrite(filename, image_bgr)
        print(f">> 이미지 저장 완료: {filename}")
        print(f">> 이미지 크기: {image.shape}")
        
        # 이미지 미리보기 (창 띄우기)
        cv2.imshow("Robot Camera View", image_bgr)
        print(">> 아무 키나 누르면 종료...")
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    else:
        print("!! 이미지 캡처 실패")
    
    # 5. 시뮬레이션 종료
    sim.simxStopSimulation(client.client_id, simConst.simx_opmode_blocking)
    sim.simxFinish(client.client_id)
    print(">> 종료")

if __name__ == "__main__":
    main()
