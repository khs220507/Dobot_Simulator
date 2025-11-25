#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
K1 로봇 모의기 - GUI 버전
"""

import sys
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                               QHBoxLayout, QPushButton, QTextEdit, QLabel, 
                               QGroupBox, QStatusBar, QScrollArea)
from PySide6.QtCore import QThread, Signal, Qt
from PySide6.QtGui import QFont, QTextCursor
from k1_simulator import K1Simulator
import time

class SimulatorThread(QThread):
    """모의기를 별도 스레드에서 실행"""
    log_signal = Signal(str, str)  # (메시지, 타입)
    status_signal = Signal(str, bool)  # (상태, 실행중)
    
    def __init__(self):
        super().__init__()
        self.simulator = None
        self.running = False
    
    def run(self):
        """모의기 실행"""
        try:
            self.simulator = K1Simulator()
            self.running = True
            self.status_signal.emit("실행 중", True)
            self.log_signal.emit("[시스템] 모의기 시작", "info")
            
            # 모의기 시작
            self.simulator.start()
            
            # 실행 중 대기
            while self.running:
                time.sleep(0.1)
                
        except Exception as e:
            self.log_signal.emit(f"[오류] {str(e)}", "error")
            self.status_signal.emit("오류", False)
    
    def stop(self):
        """모의기 중지"""
        self.running = False
        if self.simulator:
            self.simulator.stop()
        self.status_signal.emit("중지됨", False)
        self.log_signal.emit("[시스템] 모의기 중지", "info")


class K1SimulatorUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.simulator_thread = None
        self.init_ui()
    
    def init_ui(self):
        """UI 초기화"""
        self.setWindowTitle("K1 로봇 모의기")
        self.setGeometry(100, 100, 1000, 700)
        
        # 중앙 위젯
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        # 메인 레이아웃
        main_layout = QVBoxLayout()
        central_widget.setLayout(main_layout)
        
        # 제목
        title_label = QLabel("K1 로봇 모의기")
        title_font = QFont()
        title_font.setPointSize(16)
        title_font.setBold(True)
        title_label.setFont(title_font)
        title_label.setAlignment(Qt.AlignCenter)
        main_layout.addWidget(title_label)
        
        # 제어 패널
        control_group = QGroupBox("제어")
        control_layout = QHBoxLayout()
        
        self.start_button = QPushButton("시작")
        self.start_button.setStyleSheet("background-color: #4CAF50; color: white; font-size: 14px; padding: 10px;")
        self.start_button.clicked.connect(self.start_simulator)
        
        self.stop_button = QPushButton("중지")
        self.stop_button.setStyleSheet("background-color: #f44336; color: white; font-size: 14px; padding: 10px;")
        self.stop_button.clicked.connect(self.stop_simulator)
        self.stop_button.setEnabled(False)
        
        self.clear_button = QPushButton("로그 지우기")
        self.clear_button.setStyleSheet("background-color: #2196F3; color: white; font-size: 14px; padding: 10px;")
        self.clear_button.clicked.connect(self.clear_logs)
        
        control_layout.addWidget(self.start_button)
        control_layout.addWidget(self.stop_button)
        control_layout.addWidget(self.clear_button)
        control_layout.addStretch()
        
        control_group.setLayout(control_layout)
        main_layout.addWidget(control_group)
        
        # 상태 정보
        status_group = QGroupBox("상태 정보")
        status_layout = QVBoxLayout()
        
        # 포트 정보
        ports_layout = QHBoxLayout()
        ports_layout.addWidget(QLabel("로봇 명령어 포트: 29999"))
        ports_layout.addWidget(QLabel("로봇 피드백 포트: 30004"))
        ports_layout.addWidget(QLabel("서버 포트: 6601"))
        ports_layout.addStretch()
        status_layout.addLayout(ports_layout)
        
        # 실행 상태
        self.status_label = QLabel("상태: 대기 중")
        self.status_label.setStyleSheet("font-size: 12px; padding: 5px;")
        status_layout.addWidget(self.status_label)
        
        status_group.setLayout(status_layout)
        main_layout.addWidget(status_group)
        
        # 로그 영역
        log_group = QGroupBox("로그")
        log_layout = QVBoxLayout()
        
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setFont(QFont("Consolas", 9))
        self.log_text.setStyleSheet("background-color: #1e1e1e; color: #d4d4d4;")
        log_layout.addWidget(self.log_text)
        
        log_group.setLayout(log_layout)
        main_layout.addWidget(log_group)
        
        # 상태바
        self.statusBar().showMessage("준비됨")
        
        # 초기 로그
        self.add_log("K1 로봇 모의기 준비 완료", "info")
        self.add_log("시작 버튼을 눌러 모의기를 실행하세요", "info")
    
    def start_simulator(self):
        """모의기 시작"""
        if self.simulator_thread and self.simulator_thread.isRunning():
            return
        
        self.simulator_thread = SimulatorThread()
        self.simulator_thread.log_signal.connect(self.add_log)
        self.simulator_thread.status_signal.connect(self.update_status)
        
        # 모의기에 로그 콜백 설정
        def log_callback(message, log_type):
            self.add_log(message, log_type)
        
        self.simulator_thread.start()
        
        # 모의기가 시작된 후 콜백 설정
        def set_callback():
            time.sleep(0.5)  # 모의기 시작 대기
            if self.simulator_thread.simulator:
                self.simulator_thread.simulator.set_log_callback(log_callback)
        
        import threading
        threading.Thread(target=set_callback, daemon=True).start()
        
        self.start_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self.statusBar().showMessage("모의기 실행 중...")
    
    def stop_simulator(self):
        """모의기 중지"""
        if self.simulator_thread:
            self.simulator_thread.stop()
            self.simulator_thread.wait(2000)  # 최대 2초 대기
        
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.statusBar().showMessage("모의기 중지됨")
    
    def clear_logs(self):
        """로그 지우기"""
        self.log_text.clear()
        self.add_log("로그가 지워졌습니다", "info")
    
    def add_log(self, message, log_type="info"):
        """로그 추가"""
        timestamp = time.strftime("%H:%M:%S")
        
        # 타입에 따른 색상
        colors = {
            "info": "#4CAF50",
            "error": "#f44336",
            "warning": "#FF9800",
            "received": "#2196F3",
            "sent": "#9C27B0"
        }
        
        color = colors.get(log_type, "#d4d4d4")
        formatted_message = f'<span style="color: #888;">[{timestamp}]</span> <span style="color: {color};">{message}</span>'
        
        self.log_text.append(formatted_message)
        
        # 자동 스크롤
        cursor = self.log_text.textCursor()
        cursor.movePosition(QTextCursor.End)
        self.log_text.setTextCursor(cursor)
    
    def update_status(self, status, running):
        """상태 업데이트"""
        if running:
            self.status_label.setText(f"상태: {status}")
            self.status_label.setStyleSheet("font-size: 12px; padding: 5px; color: #4CAF50; font-weight: bold;")
        else:
            self.status_label.setText(f"상태: {status}")
            self.status_label.setStyleSheet("font-size: 12px; padding: 5px; color: #888;")
    
    def closeEvent(self, event):
        """창 닫기 이벤트"""
        if self.simulator_thread and self.simulator_thread.isRunning():
            self.stop_simulator()
        event.accept()


def main():
    """메인 함수"""
    app = QApplication(sys.argv)
    
    # 다크 테마 스타일
    app.setStyleSheet("""
        QMainWindow {
            background-color: #2b2b2b;
            color: #d4d4d4;
        }
        QGroupBox {
            font-weight: bold;
            border: 2px solid #555;
            border-radius: 5px;
            margin-top: 10px;
            padding-top: 10px;
            background-color: #333;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding: 0 5px;
        }
        QLabel {
            color: #d4d4d4;
        }
        QPushButton {
            min-width: 100px;
            border-radius: 5px;
        }
        QPushButton:disabled {
            background-color: #555;
            color: #888;
        }
    """)
    
    window = K1SimulatorUI()
    window.show()
    
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

