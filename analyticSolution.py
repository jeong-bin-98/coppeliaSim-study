"""

"""
import os
import time
import numpy as np
import sim
import simConst
from dotenv import load_dotenv

from coppeliasim_client import Coppeliasim_client
from socket_server import SocketServer

load_dotenv()

def main():
    # 소켓 설정 (.env에서 로드)
    HOST = os.getenv('SOCKET_HOST')
    PORT = int(os.getenv('SOCKET_PORT'))
    LOOP_INTERVAL = 0.025

    running = True
    
    # --- 1. Remote API 연결 ---
    client = Coppeliasim_client()
    client.check_connection()

    # --- 2. 핸들 초기화 ---
    client.initialize_handles()
    
    # --- 3. 시뮬레이션 시작 ---
    sim.simxStartSimulation(client.client_id, simConst.simx_opmode_blocking)
    client.start_streaming()
    print(">> Simulation Started")
    
    time.sleep(1)

    # --- 소켓 서버 시작 ---
    socket_server = SocketServer(HOST, PORT)

    print("[안내] 다른 터미널에서 'python target_input.py' 실행하여 좌표 입력\n")
    time.sleep(2)
    

    try:
        while running:




            print("-" * 60)
            print("-" * 60)

            time.sleep(LOOP_INTERVAL)
   
    except KeyboardInterrupt:
        print("\n>> 종료 요청 받음.")
        running = False
    
    finally:
        running = False
        socket_server.stop()
        sim.simxStopSimulation(client.client_id, simConst.simx_opmode_blocking)
        sim.simxFinish(client.client_id)
        print(">> Remote API 연결 종료")

if __name__ == "__main__":
    main()