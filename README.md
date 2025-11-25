# K1 로봇 모의기

K1 로봇 시스템을 시뮬레이션하는 독립적인 모의기 프로젝트입니다.

## 기능

### 1. 로봇 명령어 서버 (포트 29999)
- 로봇 명령어를 받아서 적절한 응답을 보냅니다
- 지원 명령어:
  - `RunScript(script_name)` - 스크립트 실행
  - `Stop()` - 정지
  - `EnableRobot()`, `DisableRobot()`
  - `ToolDO()`, `MovJ()`, `ClearError()`, `Pause()`, `Continue()` 등

### 2. 로봇 피드백 서버 (포트 30004)
- 바이너리 피드백 데이터를 125Hz로 전송합니다
- 로봇 상태 정보 포함 (관절 위치, 속도, 모드 등)

### 3. 서버 (포트 6601)
- K1 시스템에서 메시지를 받아서 응답을 보냅니다
- 메시지 패턴 매핑:
  - `INPUT_5` → `INPUT_START_5` 응답
  - `OUTPUT_5` → `OUTPUT_START_5` 응답
  - `SHAKE_5` → `SHAKE_START_5` 응답
  - `SHAPING_5` → `SHAPING_START_5` 응답
  - `SHAPING_OUTPUT_5` → `SHAPING_OUTPUT_START_5` 응답
  - `E_OUTPUT_5` → `E_OUTPUT_START_5` 응답
  - `E_SHAPING_OUTPUT_5` → `E_SHAPING_OUTPUT_START_5` 응답
  - `MOVE_5` → `MOVE_START_5` 응답
  - `CLEAN_5` → `Connect_Success` 응답
  - `connect` → `Connect_Success` 응답

## 설치

```bash
pip install -r requirements.txt
```

## 실행

```bash
python k1_simulator_ui.py
```

모의기는 다음 포트에서 대기합니다:
- 로봇 명령어 포트: 29999
- 로봇 피드백 포트: 30004
- 서버 포트: 6601

시작/중지 버튼으로 모의기를 제어할 수 있습니다.

## 사용 예시

1. K1 시스템이 서버(모의기)로 메시지 전송: `INPUT_5`
2. 모의기가 즉시 `Connect_Success` 응답
3. 약 0.2초 후 모의기가 `INPUT_START_5` 메시지를 K1 시스템으로 전송

이를 통해 실제 로봇 없이도 K1 시스템을 테스트할 수 있습니다.

