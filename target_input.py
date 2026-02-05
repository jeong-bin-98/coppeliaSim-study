"""
타겟 좌표 입력 클라이언트
터미널에서 실행하여 좌표를 입력하면 analyticSolution.py로 전송
"""
import os
import socket
from dotenv import load_dotenv
import struct

load_dotenv()

# 소켓 설정
HOST = os.getenv('SOCKET_HOST')
PORT = int(os.getenv('SOCKET_PORT'))

def main():
    print("=" * 50)
    print("원하는 위치, 회전 값을 입력하세요")
    print("=" * 50)
    print("[사용법] x y z roll pitch yaw (예: 0.3 0.2 0.4 0 3.14 0)")
    print("[종료] Ctrl+C")
    print()

    while True:
        try:
            user_input = input(">> 좌표/회전 입력: ").strip()
            
            # 입력값 검증
            coords = user_input.split()
            if len(coords) != 6:
                print("[오류] 형식: x y z roll pitch yaw (6개 값 필요)")
                continue
            
            try:
                data = [float(val) for val in coords]
            except ValueError:
                print("[오류] 숫자를 입력해주세요.")
                continue
            
            # 서버로 전송
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.settimeout(2)
                    s.connect((HOST, PORT))
                    # L-V(Length-Value) 프로토콜로 전송
                    # Value: 좌표+회전 데이터 (6 floats)
                    value_data = struct.pack('ffffff', *data)   
                    length_data = struct.pack('I', len(value_data))  # Length: 데이터 길이
                    s.sendall(length_data + value_data)

                    print(f"[전송 완료] Pos({data[0]}, {data[1]}, {data[2]}) / Rot({data[3]}, {data[4]}, {data[5]})")
            except ConnectionRefusedError:
                print("[오류] 시뮬레이션 서버가 실행 중이 아닙니다.")
            except socket.timeout:
                print("[오류] 연결 시간 초과")
                
        except KeyboardInterrupt:
            print("\n종료합니다.")
            break

if __name__ == "__main__":
    main()
