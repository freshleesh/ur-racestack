# unicorn3: 새 스택이나 새 트랙에서 첫 주행

[English](FIRST_DRIVE.md)

두 사람: 한 명은 게임패드(데드맨), 한 명은 ur-pit과 E-STOP. 3단계가 끝날 때까지 TUNE & MAPS 변수의 게이트 상한은
`max_auto_speed` 1.0, `joy_max_speed` 1.5 (m/s).

## 1. 받침대 위 (바퀴를 띄우고, 약 15분)

| 확인 | 방법 | 통과 |
|---|---|---|
| 배터리 | 헤더 BAT | 14.8 V 이상 (4S) |
| 센서 | CONTROL BOARD: 2D 라이다(slot: GL-5), VESC, IMU, TF, 게임패드, 게이트 | 모두 running; /scan 40 Hz (ur-pit.yaml에 적힌 GL-5 값, unicorn3에서 아직 안 잼), /imu/data 약 200 Hz, /vesc/sensors/core 50 Hz |
| 패드 없으면 멈춤 | 게이트 켜고 패드 끔 | 바퀴 정지, /drive_gate/state가 정지 |
| 수동 | 사람 버튼(LB)을 누르고 스틱 | 바퀴 방향이 맞음; 스틱 왼쪽 = 조향 왼쪽 |
| 데드맨 | 바퀴가 도는 중 LB를 놓음 | 0.5 s 안에 정지 |
| 자율은 버튼 필요 | 제어기를 켜고 자율 버튼(RB)을 안 누름 | 바퀴 정지 |
| 자율 상한 | 제어기와 2D SLAM(위치 추정)을 켜고 RB를 누름(아무 트랙) | 바퀴 속도가 `max_auto_speed`를 넘지 않음 |
| 위치 추정 끊김 | RB를 누른 채 2D SLAM을 끔 | 0.2 s 안에 정지; /drive_gate/state가 SensorsStale (/scan이 끊겨도) |
| E-STOP | 도는 중 ur-pit E-STOP | 바로 정지; 차를 움직이는 모듈 꺼짐 |
| 링크 끊김 | RB를 누른 채 노트북 WiFi를 끔 | 0.5 s 안에 정지 (데드맨은 패드가 지키고 ur-pit은 고리 밖) |
| VESC timeout (차마다 한 번) | 게이트 끔. 먼저 VESC 설정을 내보내(VESC Tool, USB) `cars/unicorn3/vesc/`에 커밋. App > General > Timeout을 500 ms로 바꿔 쓰고 다시 내보냄. 그 뒤 컨테이너에서 `bench_test.py timeout` | 마지막 명령 → 바퀴 정지 1.0 s 미만(예전 1.29 s; 0.5 s에 회전 감속이 더해짐); 그 뒤 링크 끊김을 다시 |
| 받침대 버튼 | CONTROL BOARD 액션 Wheels 0.5 m/s, Steer left/right | 이름대로 |

## 2. 트랙 지도 (바닥, 게임패드로만)

`slam_mode` mapping으로 2D SLAM을 켜고 천천히 한두 바퀴; Map tools > Save SLAM map as; Clean map + raceline
(docs/MAPS.md); `map` = 새 지도, `slam_mode` localization; Apply.

## 3. 첫 자율 주행

TUNE & MAPS > Preset `first_drive` > Load (속도 상한 0.3). RACE에서 차가 레이스라인 위에 있는지 확인. RB를 누른 채
한 바퀴. 그다음 속도 상한을 조금씩 올리고(주행 중에도 됨), 게이트 `max_auto_speed`는 주행 사이에 올립니다.
좋으면 튜닝을 잠그고 프리셋으로 저장합니다.
