#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
K1 로봇 모의기
로봇 메시지를 받아서 적절한 응답을 보내주는 시뮬레이터입니다.
"""

import socket
import threading
import time
import numpy as np
import struct
import re

# 기본 설정
ROBOT_HOST = '0.0.0.0'  # 모든 인터페이스에서 수신
ROBOT_PORT = 29999  # 명령어 포트
ROBOT_FEEDBACK_PORT = 30004  # 피드백 포트
SERVER_PORT = 6601  # 서버 포트 (K1 시스템에서 메시지를 받는 포트)

class K1Simulator:
    def __init__(self, host='0.0.0.0', command_port=29999, feedback_port=30004, server_port=6601):
        self.host = host
        self.command_port = command_port
        self.feedback_port = feedback_port
        self.server_port = server_port
        
        self.command_server = None
        self.feedback_server = None
        self.server_socket = None  # 서버 소켓 (K1 시스템에서 메시지를 받음)
        self.command_clients = []
        self.feedback_clients = []
        self.server_clients = []  # 서버 클라이언트 (K1 시스템 연결)
        
        self.running = False
        
        # 로봇 상태
        self.robot_enabled = False
        self.current_script = None
        self.script_running = False
        
        # 피드백 데이터 타입 정의 (tcp_manager.py와 동일)
        self.feedback_dtype = np.dtype([
            ('len', np.uint16,),
            ('reserve', np.byte, (6,)),
            ('DigitalInputs', np.uint64,),
            ('DigitalOutputs', np.uint64,),
            ('RobotMode', np.uint64,),
            ('TimeStamp', np.uint64,),
            ('RunTime', np.uint64,),
            ('TestValue', np.uint64,),
            ('reserve2', np.byte, (8,)),
            ('SpeedScaling', np.float64,),
            ('reserve3', np.byte, (16,)),
            ('VRobot', np.float64,),
            ('IRobot', np.float64,),
            ('ProgramState', np.float64,),
            ('SafetyOIn', np.uint16,),
            ('SafetyOOut', np.uint16,),
            ('reserve4', np.byte, (76,)),
            ('QTarget', np.float64, (6,)),
            ('QDTarget', np.float64, (6,)),
            ('QDDTarget', np.float64, (6,)),
            ('ITarget', np.float64, (6,)),
            ('MTarget', np.float64, (6,)),
            ('QActual', np.float64, (6,)),
            ('QDActual', np.float64, (6,)),
            ('IActual', np.float64, (6,)),
            ('ActualTCPForce', np.float64, (6,)),
            ('ToolVectorActual', np.float64, (6,)),
            ('TCPSpeedActual', np.float64, (6,)),
            ('TCPForce', np.float64, (6,)),
            ('ToolVectorTarget', np.float64, (6,)),
            ('TCPSpeedTarget', np.float64, (6,)),
            ('MotorTemperatures', np.float64, (6,)),
            ('JointModes', np.float64, (6,)),
            ('VActual', np.float64, (6,)),
            ('HandType', np.byte, (4,)),
            ('User', np.byte,),
            ('Tool', np.byte,),
            ('RunQueuedCmd', np.byte,),
            ('PauseCmdFlag', np.byte,),
            ('VelocityRatio', np.byte,),
            ('AccelerationRatio', np.byte,),
            ('reserve5', np.byte,),
            ('XYZVelocityRatio', np.byte,),
            ('RVelocityRatio', np.byte,),
            ('XYZAccelerationRatio', np.byte,),
            ('RAccelerationRatio', np.byte,),
            ('reserve6', np.byte, (2,)),
            ('BrakeStatus', np.byte,),
            ('EnableStatus', np.byte,),
            ('DragStatus', np.byte,),
            ('RunningStatus', np.byte,),
            ('ErrorStatus', np.byte,),
            ('JogStatusCR', np.byte,),
            ('CRRobotType', np.byte,),
            ('DragButtonSignal', np.byte,),
            ('EnableButtonSignal', np.byte,),
            ('RecordButtonSignal', np.byte,),
            ('ReappearButtonSignal', np.byte,),
            ('JawButtonSignal', np.byte,),
            ('SixForceOnline', np.byte,),
            ('CollisionState', np.byte,),
            ('ArmApproachState', np.byte,),
            ('J4ApproachState', np.byte,),
            ('J5ApproachState', np.byte,),
            ('J6ApproachState', np.byte,),
            ('reserve7', np.byte, (61,)),
            ('VibrationDisZ', np.float64,),
            ('CurrentCommandId', np.uint64,),
            ('MActual', np.float64, (6,)),
            ('Load', np.float64,),
            ('CenterX', np.float64,),
            ('CenterY', np.float64,),
            ('CenterZ', np.float64,),
            ('UserValue[6]', np.float64, (6,)),
            ('ToolValue[6]', np.float64, (6,)),
            ('reserve8', np.byte, (8,)),
            ('SixForceValue', np.float64, (6,)),
            ('TargetQuaternion', np.float64, (4,)),
            ('ActualQuaternion', np.float64, (4,)),
            ('AutoManualMode', np.uint16,),
            ('ExportStatus', np.uint16,),
            ('SafetyState', np.byte,),
            ('reserve9', np.byte, (19,))
        ])
        
    def start(self):
        """모의기 시작"""
        self.running = True
        print(f"[K1 모의기] 시작 중...")
        print(f"[K1 모의기] 로봇 명령어 포트: {self.command_port}")
        print(f"[K1 모의기] 로봇 피드백 포트: {self.feedback_port}")
        print(f"[K1 모의기] 서버 포트: {self.server_port} (K1 시스템에서 메시지 수신)")
        
        # 명령어 서버 시작 (로봇 명령어용)
        command_thread = threading.Thread(target=self._start_command_server, daemon=True)
        command_thread.start()
        
        # 피드백 서버 시작 (로봇 피드백용)
        feedback_thread = threading.Thread(target=self._start_feedback_server, daemon=True)
        feedback_thread.start()
        
        # 서버 시작 (K1 시스템에서 메시지를 받아서 응답)
        server_thread = threading.Thread(target=self._start_server, daemon=True)
        server_thread.start()
        
        print(f"[K1 모의기] 모의기가 실행 중입니다. 종료하려면 Ctrl+C를 누르세요.")
        
    def stop(self):
        """모의기 중지"""
        self.running = False
        
        # 모든 클라이언트 연결 종료
        for client in self.command_clients:
            try:
                client.close()
            except:
                pass
        
        for client in self.feedback_clients:
            try:
                client.close()
            except:
                pass
        
        for client in self.server_clients:
            try:
                client.close()
            except:
                pass
        
        # 서버 소켓 종료
        if self.command_server:
            try:
                self.command_server.close()
            except:
                pass
        
        if self.feedback_server:
            try:
                self.feedback_server.close()
            except:
                pass
        
        if self.server_socket:
            try:
                self.server_socket.close()
            except:
                pass
        
        print(f"[K1 모의기] 모의기가 중지되었습니다.")
    
    def _start_command_server(self):
        """명령어 서버 시작"""
        try:
            self.command_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.command_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.command_server.bind((self.host, self.command_port))
            self.command_server.listen(5)
            print(f"[명령어 서버] {self.host}:{self.command_port}에서 대기 중...")
            
            while self.running:
                try:
                    client_socket, address = self.command_server.accept()
                    print(f"[명령어 서버] 클라이언트 연결: {address}")
                    self.command_clients.append(client_socket)
                    
                    # 각 클라이언트에 대한 핸들러 스레드 시작
                    client_thread = threading.Thread(
                        target=self._handle_command_client,
                        args=(client_socket, address),
                        daemon=True
                    )
                    client_thread.start()
                except Exception as e:
                    if self.running:
                        print(f"[명령어 서버] 오류: {e}")
        except Exception as e:
            print(f"[명령어 서버] 서버 시작 실패: {e}")
    
    def _start_feedback_server(self):
        """피드백 서버 시작"""
        try:
            self.feedback_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.feedback_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.feedback_server.bind((self.host, self.feedback_port))
            self.feedback_server.listen(5)
            print(f"[피드백 서버] {self.host}:{self.feedback_port}에서 대기 중...")
            
            while self.running:
                try:
                    client_socket, address = self.feedback_server.accept()
                    print(f"[피드백 서버] 클라이언트 연결: {address}")
                    self.feedback_clients.append(client_socket)
                    
                    # 각 클라이언트에 대한 피드백 전송 스레드 시작
                    feedback_thread = threading.Thread(
                        target=self._send_feedback_loop,
                        args=(client_socket, address),
                        daemon=True
                    )
                    feedback_thread.start()
                except Exception as e:
                    if self.running:
                        print(f"[피드백 서버] 오류: {e}")
        except Exception as e:
            print(f"[피드백 서버] 서버 시작 실패: {e}")
    
    def _handle_command_client(self, client_socket, address):
        """명령어 클라이언트 처리"""
        try:
            while self.running:
                try:
                    # 데이터 수신
                    data = client_socket.recv(4096)
                    if not data:
                        break
                    
                    command = data.decode('utf-8', errors='ignore').strip()
                    print(f"[명령어 수신] {address}: {command}")
                    
                    # 명령어 처리 및 응답 전송
                    response = self._process_command(command)
                    if response:
                        client_socket.send(response.encode('utf-8'))
                        print(f"[응답 전송] {address}: {response}")
                    
                except socket.timeout:
                    continue
                except Exception as e:
                    print(f"[명령어 처리 오류] {address}: {e}")
                    break
        except Exception as e:
            print(f"[명령어 클라이언트 오류] {address}: {e}")
        finally:
            try:
                client_socket.close()
                if client_socket in self.command_clients:
                    self.command_clients.remove(client_socket)
                print(f"[명령어 서버] 클라이언트 연결 종료: {address}")
            except:
                pass
    
    def _process_command(self, command):
        """명령어 처리 및 응답 생성"""
        # RunScript 명령어 처리
        if command.startswith("RunScript("):
            match = re.match(r"RunScript\(([^)]+)\)", command)
            if match:
                script_name = match.group(1)
                self.current_script = script_name
                self.script_running = True
                print(f"[명령어 처리] RunScript 실행: {script_name}")
                
                # 비동기로 완료 응답 전송 (시뮬레이션을 위해 약간의 지연)
                threading.Timer(0.5, self._send_script_complete, args=(script_name,)).start()
                
                return None  # 즉시 응답 없음 (나중에 완료 메시지 전송)
        
        # Stop 명령어 처리
        elif command == "Stop()":
            self.script_running = False
            self.current_script = None
            print(f"[명령어 처리] Stop 실행")
            
            # 비동기로 완료 응답 전송
            threading.Timer(0.3, self._send_stop_complete).start()
            
            return None
        
        # EnableRobot 명령어 처리
        elif command.startswith("EnableRobot"):
            self.robot_enabled = True
            print(f"[명령어 처리] EnableRobot 실행")
            return "0,{},EnableRobot()\n"
        
        # DisableRobot 명령어 처리
        elif command == "DisableRobot()":
            self.robot_enabled = False
            print(f"[명령어 처리] DisableRobot 실행")
            return "0,{},DisableRobot()\n"
        
        # ToolDO 명령어 처리
        elif command.startswith("ToolDO"):
            print(f"[명령어 처리] ToolDO 실행: {command}")
            return "0,{},ToolDO()\n"
        
        # MovJ 명령어 처리
        elif command.startswith("MovJ"):
            print(f"[명령어 처리] MovJ 실행: {command}")
            return "0,{},MovJ()\n"
        
        # ClearError 명령어 처리
        elif command == "ClearError()":
            print(f"[명령어 처리] ClearError 실행")
            return "0,{},ClearError()\n"
        
        # Pause 명령어 처리
        elif command == "Pause()":
            print(f"[명령어 처리] Pause 실행")
            return "0,{},Pause()\n"
        
        # Continue 명령어 처리
        elif command == "Continue()":
            print(f"[명령어 처리] Continue 실행")
            return "0,{},Continue()\n"
        
        # 기타 명령어
        else:
            print(f"[명령어 처리] 알 수 없는 명령어: {command}")
            return "0,{},UnknownCommand()\n"
    
    def _send_script_complete(self, script_name):
        """RunScript 완료 메시지 전송"""
        response = f"-5,{{}},RunScript({script_name});\n"
        for client in self.command_clients[:]:  # 복사본 사용
            try:
                client.send(response.encode('utf-8'))
                print(f"[응답 전송] RunScript 완료: {response.strip()}")
            except:
                if client in self.command_clients:
                    self.command_clients.remove(client)
    
    def _send_stop_complete(self):
        """Stop 완료 메시지 전송"""
        response = "0,{},Stop()\n"
        for client in self.command_clients[:]:  # 복사본 사용
            try:
                client.send(response.encode('utf-8'))
                print(f"[응답 전송] Stop 완료: {response.strip()}")
            except:
                if client in self.command_clients:
                    self.command_clients.remove(client)
    
    def _send_feedback_loop(self, client_socket, address):
        """피드백 데이터 전송 루프"""
        try:
            # 피드백 데이터 초기화
            feedback_data = np.zeros(1, dtype=self.feedback_dtype)[0]
            
            # 기본값 설정 (구조체의 전체 바이트 크기)
            struct_size = self.feedback_dtype.itemsize
            feedback_data['len'] = struct_size
            feedback_data['RobotMode'] = 7  # Running mode
            feedback_data['TimeStamp'] = int(time.time() * 1000000)  # 마이크로초
            feedback_data['SpeedScaling'] = 1.0
            feedback_data['EnableStatus'] = 1 if self.robot_enabled else 0
            feedback_data['RunningStatus'] = 1 if self.script_running else 0
            feedback_data['ErrorStatus'] = 0
            
            # 관절 위치 초기값 (예시)
            feedback_data['QActual'] = [0.0, -90.0, 90.0, 0.0, 90.0, 0.0]
            feedback_data['QTarget'] = [0.0, -90.0, 90.0, 0.0, 90.0, 0.0]
            
            print(f"[피드백 서버] 클라이언트 {address}에 피드백 전송 시작")
            
            while self.running:
                try:
                    # 타임스탬프 업데이트
                    feedback_data['TimeStamp'] = int(time.time() * 1000000)
                    feedback_data['RunTime'] = int(time.time() * 1000000)
                    
                    # 로봇 상태 업데이트
                    feedback_data['EnableStatus'] = 1 if self.robot_enabled else 0
                    feedback_data['RunningStatus'] = 1 if self.script_running else 0
                    
                    # 바이너리 데이터 전송
                    binary_data = feedback_data.tobytes()
                    client_socket.send(binary_data)
                    
                    # 125Hz (8ms 간격)로 전송
                    time.sleep(0.008)
                    
                except socket.timeout:
                    continue
                except Exception as e:
                    print(f"[피드백 전송 오류] {address}: {e}")
                    break
        except Exception as e:
            print(f"[피드백 클라이언트 오류] {address}: {e}")
        finally:
            try:
                client_socket.close()
                if client_socket in self.feedback_clients:
                    self.feedback_clients.remove(client_socket)
                print(f"[피드백 서버] 클라이언트 연결 종료: {address}")
            except:
                pass
    
    def _start_server(self):
        """서버 시작 (K1 시스템에서 메시지를 받아서 응답)"""
        try:
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind((self.host, self.server_port))
            self.server_socket.listen(5)
            print(f"[서버] {self.host}:{self.server_port}에서 대기 중...")
            
            while self.running:
                try:
                    client_socket, address = self.server_socket.accept()
                    print(f"[서버] 클라이언트 연결: {address}")
                    self.server_clients.append(client_socket)
                    
                    # 각 클라이언트에 대한 핸들러 스레드 시작
                    client_thread = threading.Thread(
                        target=self._handle_server_client,
                        args=(client_socket, address),
                        daemon=True
                    )
                    client_thread.start()
                except Exception as e:
                    if self.running:
                        print(f"[서버] 오류: {e}")
        except Exception as e:
            print(f"[서버] 서버 시작 실패: {e}")
    
    def _handle_server_client(self, client_socket, address):
        """서버 클라이언트 처리 (K1 시스템에서 메시지 수신 및 응답)"""
        try:
            while self.running:
                try:
                    # 데이터 수신
                    data = client_socket.recv(4096)
                    if not data:
                        break
                    
                    message = data.decode('utf-8', errors='ignore').strip()
                    print(f"[서버 수신] {address}: {message}")
                    
                    # 로그 콜백 호출 (UI가 있는 경우)
                    if hasattr(self, 'log_callback'):
                        self.log_callback(f"[서버 수신] {message}", "received")
                    
                    # 메시지 처리 및 응답 전송
                    response = self._process_server_message(message)
                    if response:
                        client_socket.send(response.encode('utf-8'))
                        print(f"[서버 응답] {address}: {response.strip()}")
                        # 로그 콜백 호출 (UI가 있는 경우)
                        if hasattr(self, 'log_callback'):
                            self.log_callback(f"[서버 응답] {response.strip()}", "sent")
                    
                except socket.timeout:
                    continue
                except Exception as e:
                    print(f"[서버 처리 오류] {address}: {e}")
                    break
        except Exception as e:
            print(f"[서버 클라이언트 오류] {address}: {e}")
        finally:
            try:
                client_socket.close()
                if client_socket in self.server_clients:
                    self.server_clients.remove(client_socket)
                print(f"[서버] 클라이언트 연결 종료: {address}")
            except:
                pass
    
    def _process_server_message(self, message):
        """서버 메시지 처리 및 응답 생성 (K1 시스템에서 받은 메시지에 대한 응답)"""
        # INPUT_X 메시지 처리 → INPUT_START_X → INPUT_SHIFT_START_X → INPUT_SHIFT_END_X → INPUT_END_X 응답
        if message.startswith("INPUT_") and not message.startswith("INPUT_START") and not message.startswith("INPUT_END") and not message.startswith("INPUT_SHIFT"):
            match = re.match(r"INPUT_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] INPUT_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                # 순차적으로 응답 전송 (5초 간격)
                threading.Timer(0.2, self._send_to_server_clients, args=(f"INPUT_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"INPUT_SHIFT_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"INPUT_SHIFT_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"INPUT_END_{slot}\n",)).start()
                return "Connect_Success\n"  # 연결 성공 응답
        
        # OUTPUT_X 메시지 처리 → OUTPUT_START_X → OUTPUT_MOTION_START_X → OUTPUT_MOTION_END_X → OUTPUT_END_X 응답
        elif message.startswith("OUTPUT_") and not message.startswith("OUTPUT_START") and not message.startswith("OUTPUT_END") and not message.startswith("OUTPUT_MOTION"):
            match = re.match(r"OUTPUT_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] OUTPUT_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"OUTPUT_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"OUTPUT_MOTION_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"OUTPUT_MOTION_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"OUTPUT_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # E_OUTPUT_X 메시지 처리 → E_OUTPUT_START_X → OUTPUT_MOTION_START_X → OUTPUT_MOTION_END_X → E_OUTPUT_END_X 응답
        elif message.startswith("E_OUTPUT_") and not message.startswith("E_OUTPUT_START") and not message.startswith("E_OUTPUT_END"):
            match = re.match(r"E_OUTPUT_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] E_OUTPUT_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"E_OUTPUT_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"OUTPUT_MOTION_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"OUTPUT_MOTION_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"E_OUTPUT_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # SHAKE_X 메시지 처리 → SHAKE_START_X → SHAKE_MOTION_START_X → SHAKE_MOTION_END_X → SHAKE_END_X 응답
        elif message.startswith("SHAKE_") and not message.startswith("SHAKE_START") and not message.startswith("SHAKE_END") and not message.startswith("SHAKE_MOTION"):
            match = re.match(r"SHAKE_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] SHAKE_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"SHAKE_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"SHAKE_MOTION_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"SHAKE_MOTION_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"SHAKE_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # SHAPING_X 메시지 처리 → SHAPING_START_X → SHAPING_MOTION_START_X → SHAPING_MOTION_END_X → SHAPING_END_X 응답
        elif message.startswith("SHAPING_") and not message.startswith("SHAPING_START") and not message.startswith("SHAPING_END") and not message.startswith("SHAPING_MOTION") and not message.startswith("SHAPING_OUTPUT"):
            match = re.match(r"SHAPING_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] SHAPING_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"SHAPING_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"SHAPING_MOTION_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"SHAPING_MOTION_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"SHAPING_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # SHAPING_OUTPUT_X 메시지 처리 → SHAPING_OUTPUT_START_X → SHAPING_OUTPUT_MOTION_START_X → SHAPING_OUTPUT_MOTION_END_X → SHAPING_OUTPUT_END_X 응답
        elif message.startswith("SHAPING_OUTPUT_") and not message.startswith("SHAPING_OUTPUT_START") and not message.startswith("SHAPING_OUTPUT_END") and not message.startswith("SHAPING_OUTPUT_MOTION"):
            match = re.match(r"SHAPING_OUTPUT_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] SHAPING_OUTPUT_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"SHAPING_OUTPUT_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"SHAPING_OUTPUT_MOTION_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"SHAPING_OUTPUT_MOTION_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"SHAPING_OUTPUT_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # E_SHAPING_OUTPUT_X 메시지 처리 → E_SHAPING_OUTPUT_START_X → SHAPING_OUTPUT_MOTION_START_X → SHAPING_OUTPUT_MOTION_END_X → E_SHAPING_OUTPUT_END_X 응답
        elif message.startswith("E_SHAPING_OUTPUT_") and not message.startswith("E_SHAPING_OUTPUT_START") and not message.startswith("E_SHAPING_OUTPUT_END"):
            match = re.match(r"E_SHAPING_OUTPUT_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] E_SHAPING_OUTPUT_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"E_SHAPING_OUTPUT_START_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"SHAPING_OUTPUT_MOTION_START_{slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"SHAPING_OUTPUT_MOTION_END_{slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"E_SHAPING_OUTPUT_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # MOVE_X 메시지 처리 → MOVE_START_X → TIMER_STOP_0 → MOVE_MOTION_START_X → TIMER_START_X → MOVE_MOTION_END_X → MOVE_END_X 응답
        elif message.startswith("MOVE_") and not message.startswith("MOVE_START") and not message.startswith("MOVE_END") and not message.startswith("MOVE_MOTION"):
            match = re.match(r"MOVE_(\d+)", message)
            if match:
                target_slot = match.group(1)  # 목적지 슬롯
                source_slot = "0"  # 시작 슬롯은 항상 0번
                print(f"[서버 메시지 처리] MOVE_{target_slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"MOVE_START_{target_slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"TIMER_STOP_{source_slot}\n",)).start()
                threading.Timer(10.2, self._send_to_server_clients, args=(f"MOVE_MOTION_START_{target_slot}\n",)).start()
                threading.Timer(15.2, self._send_to_server_clients, args=(f"TIMER_START_{target_slot}\n",)).start()
                threading.Timer(20.2, self._send_to_server_clients, args=(f"MOVE_MOTION_END_{target_slot}\n",)).start()
                threading.Timer(25.2, self._send_to_server_clients, args=(f"MOVE_END_{target_slot}\n",)).start()
                return "Connect_Success\n"
        
        # CLEAN_X 메시지 처리 → CLEAN_POS_X → CLEAN_END_X 응답
        elif message.startswith("CLEAN_"):
            match = re.match(r"CLEAN_(\d+)", message)
            if match:
                slot = match.group(1)
                print(f"[서버 메시지 처리] CLEAN_{slot} 수신 → 순차 응답 전송 (5초 간격)")
                threading.Timer(0.2, self._send_to_server_clients, args=(f"CLEAN_POS_{slot}\n",)).start()
                threading.Timer(5.2, self._send_to_server_clients, args=(f"CLEAN_END_{slot}\n",)).start()
                return "Connect_Success\n"
        
        # connect 메시지 처리
        elif message == "connect":
            print(f"[서버 메시지 처리] connect 수신 → Connect_Success 응답")
            return "Connect_Success\n"
        
        # 기타 메시지
        else:
            print(f"[서버 메시지 처리] 알 수 없는 메시지: {message}")
            return "Connect_Success\n"
    
    def _send_to_server_clients(self, message):
        """서버 클라이언트들에게 메시지 전송"""
        for client in self.server_clients[:]:  # 복사본 사용
            try:
                client.send(message.encode('utf-8'))
                print(f"[서버 전송] {message.strip()}")
                # 로그 콜백 호출 (UI가 있는 경우)
                if hasattr(self, 'log_callback'):
                    self.log_callback(f"[서버 전송] {message.strip()}", "sent")
            except:
                if client in self.server_clients:
                    self.server_clients.remove(client)
    
    def set_log_callback(self, callback):
        """로그 콜백 설정 (UI에서 사용)"""
        self.log_callback = callback



