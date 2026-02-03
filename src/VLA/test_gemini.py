"""
Gemini Robotics-ER 1.5 API 테스트
카메라 이미지와 자연어 명령을 Gemini에 전송하여 좌표 추출
"""
import os
import time
import re
from PIL import Image
from google import genai
from dotenv import load_dotenv

import sim
import simConst
from coppeliasim_client import Coppeliasim_client

load_dotenv()

# Gemini API 설정
MODEL_ID = "gemini-robotics-er-1.5-preview"
client = genai.Client(api_key=os.getenv('GEMINI_API_KEY'))

def parse_json(json_output):
    """JSON 마크다운 펜싱 파싱"""
    lines = json_output.splitlines()
    for i, line in enumerate(lines):
        if line == "```json":
            json_output = "\n".join(lines[i + 1:])
            json_output = json_output.split("```")[0]
            break
    return json_output

def extract_coordinates(response_text):
    """
    Gemini 응답에서 좌표 추출
    """
    # 패턴 1: (x, y, z) 형식
    pattern1 = r'\(?\s*(-?\d+\.?\d*)\s*,\s*(-?\d+\.?\d*)\s*,\s*(-?\d+\.?\d*)\s*\)?'
    match = re.search(pattern1, response_text)
    if match:
        return float(match.group(1)), float(match.group(2)), float(match.group(3))
    
    # 패턴 2: x=, y=, z= 형식
    pattern2 = r'x\s*[=:]\s*(-?\d+\.?\d*).*y\s*[=:]\s*(-?\d+\.?\d*).*z\s*[=:]\s*(-?\d+\.?\d*)'
    match = re.search(pattern2, response_text, re.IGNORECASE)
    if match:
        return float(match.group(1)), float(match.group(2)), float(match.group(3))
    
    return None

def main():
    # 1. API 연결 테스트
    print(">> Gemini API 연결 테스트...")
    try:
        test_response = client.models.generate_content(
            model=MODEL_ID, 
            contents="Are you there?"
        )
        print(f">> API 연결 성공: {test_response.text[:50]}...")
    except Exception as e:
        print(f"!! API 연결 실패: {e}")
        return
    
    # 2. CoppeliaSim 연결
    print("\n>> CoppeliaSim 연결 중...")
    sim_client = Coppeliasim_client()
    if not sim_client.check_connection():
        return
    
    sim_client.initialize_handles()
    
    # 3. 시뮬레이션 시작
    sim.simxStartSimulation(sim_client.client_id, simConst.simx_opmode_blocking)
    print(">> Simulation Started")
    time.sleep(1)
    
    # 4. 카메라 이미지 캡처
    print(">> 카메라 이미지 캡처 중...")
    success, image_array = sim_client.capture_image()
    
    if not success:
        print("!! 이미지 캡처 실패")
        sim.simxStopSimulation(sim_client.client_id, simConst.simx_opmode_blocking)
        return
    
    # numpy array -> PIL Image 변환
    pil_image = Image.fromarray(image_array)
    pil_image.save("gemini_input.png")
    print(">> 이미지 저장: gemini_input.png")
    
    # 5. 프롬프트 작성
    prompt = """
    이 이미지는 로봇 팔 끝에 달린 카메라에서 촬영한 것입니다.
    이미지에서 빨간색 상자(RedBox)를 찾아주세요.
    
    빨간 상자의 대략적인 위치를 로봇 좌표계로 추정해주세요.
    좌표는 (x, y, z) 형식으로 답해주세요.
    
    참고:
    - 로봇 작업 반경은 약 0.5m입니다
    - 카메라는 아래를 향하고 있습니다
    - x: 앞/뒤, y: 좌/우, z: 위/아래
    """
    
    # 6. Gemini Robotics-ER API 호출
    print("\n>> Gemini Robotics-ER API 호출 중...")
    try:
        response = client.models.generate_content(
            model=MODEL_ID,
            contents=[prompt, pil_image]
        )
        
        print("\n" + "="*50)
        print("Gemini 응답:")
        print("="*50)
        print(response.text)
        print("="*50 + "\n")
        
        # 7. 좌표 추출
        coords = extract_coordinates(response.text)
        if coords:
            print(f">> 추출된 좌표: x={coords[0]}, y={coords[1]}, z={coords[2]}")
        else:
            print(">> 좌표 추출 실패 (응답에서 좌표 형식을 찾지 못함)")
            
    except Exception as e:
        print(f"!! API 호출 실패: {e}")
    
    # 8. 시뮬레이션 종료
    sim.simxStopSimulation(sim_client.client_id, simConst.simx_opmode_blocking)
    sim.simxFinish(sim_client.client_id)
    print(">> 종료")

if __name__ == "__main__":
    main()
