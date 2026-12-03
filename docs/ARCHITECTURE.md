# racestack 시스템 구조 (차, 노트북, 시뮬레이터)

2026-11-25. 이 문서는 "무엇이 어디서 돌고, 무엇이 무엇에 기대는가"를 정한다. 주행 알고리즘(계획기, 제어기)은
`docs/next/DESIGN.md`, Control Board 규칙은 `pitwall/docs/CONTROL_BOARD.md`를 본다.

## 1. 원칙

1. **conda를 쓰지 않는다.** 차의 모든 ROS 2 코드는 Docker 이미지 하나(`unicorn-car:jazzy`)에서 돈다. 노트북의
   UR Pitwall은 ROS가 없는 Rust 프로그램이라 Linux와 macOS에서 그대로 빌드된다. 예전에 conda(RoboStack)를 쓴 이유는
   Mac에서 ROS를 돌리기 위해서였는데, 그 필요가 없어졌다.
2. **ROS는 차 밖으로 나가지 않는다.** 차의 노드들은 loopback 전용 DDS(`cyclonedds-local.xml`)로만 이야기한다.
   네트워크에 나가는 것은 셋뿐이다: Pitwall 텔레메트리(TCP 7400), Control Board(HTTP 7600), 비콘(UDP 7690).
3. **스택은 관제에 기대지 않는다.** 보드, 페이지, 노트북, WiFi 중 무엇이 죽어도 돌던 모듈은 그대로 돈다.
   보드를 다시 켜면 돌던 모듈을 넘겨받는다(adopt).
4. **차는 기본이 정지다.** 전원을 켜면 도구(텔레메트리, 센서 일부)만 뜨고, 주행 사슬은 누군가 Pitwall에서 켤 때까지
   기다린다. drive gate는 입력이 모자라면 0을 낸다(fail-closed).
5. **장치는 고정 이름으로 연다.** `/dev/ttyACMn` 번호는 전원이 들어오는 순서로 바뀐다. udev 이름(`/dev/VESC`)이나
   `/dev/serial/by-id/...`를 쓴다.

## 2. 층

```
노트북 (Linux / macOS, ROS 없음)                       차 (NUC, Ubuntu + Docker, 호스트에 ROS 없음)
┌──────────────────────────────┐          WiFi        ┌───────────────────────────────────────────────┐
│ ur-pitwall                    │  TCP 7400 텔레메트리  │ 컨테이너 ur-cb-stack-<domain> (unicorn-car:jazzy) │
│  RACE 탭      ◀───────────────┼──────────────────────┤  pitwall_bridge (Rust)                         │
│  CONTROL BOARD 탭 ◀──────────┼── HTTP 7600 ─────────┤  control_board (Rust): 모듈 시작/정지, 토픽 측정  │
│  discover     ◀──────────────┼── UDP 7690 비콘 ─────┤                                               │
│ 브라우저 (같은 보드의 웹 페이지) │                      │  모듈 (각자 프로세스 그룹, 로그 파일):             │
└──────────────────────────────┘                      │   센서: VESC, MicroStrain, Mid-360(+/scan), TF  │
                                                      │   상태 추정 → 인지/예측 → 계획 → drive gate       │
                                                      │   DDS: loopback 전용                            │
                                                      └───────────────────────────────────────────────┘
                                                       호스트: ur-netpilot (systemd, WiFi 또는 자체 hotspot)
```

| 층 | 무엇 | 어디 | 저장소 |
|---|---|---|---|
| 이미지 | `unicorn-rust:jazzy` (ROS 2 Jazzy, Rust, CycloneDDS: 빌드와 시뮬레이션) | 개발 PC, 차 | racestack `docker/Dockerfile` |
| 이미지 | `unicorn-car:jazzy` = 위 + 차 드라이버 (VESC, urg_node, MicroStrain, Livox SDK2/driver2, pointcloud_to_laserscan) | 차 | racestack `docker/Dockerfile.car` |
| 스택 | Rust 노드들 (`ros/`, `crates/`), 빌드 결과는 `ros/.install` | 이미지 안에서 빌드, 폴더는 마운트 | racestack |
| 차 프로필 | 매니페스트, 센서 launch, 장치 이름, DDS 파일 | `cars/<차>/` | racestack |
| 관제 | Control Board 라이브러리와 웹 페이지, UR Pitwall | 보드는 차, 뷰어는 노트북 | pitwall (racestack의 submodule) |
| 망 | ur-netpilot: 아는 WiFi, 없으면 자체 hotspot | 차 호스트 | pitwall `scripts/netpilot/` |
| 시뮬레이터 | 내장 시뮬레이터(`board_sim`), Isaac(외부 모듈로 연결) | 개발 PC | racestack, sim |

## 3. 차 한 대를 올리는 순서

```bash
# 개발 PC 또는 차에서, racestack 폴더(unicorn-rs) 옆에 lab stack checkout(unicorn-racing-stack)이 있을 때
docker/build_car_image.sh                       # unicorn-car:jazzy (차에서 빌드하면 옮길 필요 없음)
UR_IMAGE=unicorn-car:jazzy docker/run.sh ros/install.sh   # racestack 빌드 (이미지 안에서)
sudo pitwall/scripts/netpilot/install.sh        # 차 망: 아는 WiFi / 자체 hotspot (한 번)
cars/unicorn3/board.sh --boot --autostart-only imu,tf,pitwall --bind 0.0.0.0:7600 --token <비밀>
```

노트북에서는 `ur-pitwall --connect unicorn3`(또는 `auto`)로 붙는다. 주소를 몰라도 된다.

새 차는 `cars/unicorn3/`를 복사해 장치 이름, 라이다 IP, TF만 바꾼다. 매니페스트 규칙은 그대로다.

## 4. 무엇이 무엇에 기대나

| 죽는 것 | 영향 |
|---|---|
| 노트북, Pitwall, 브라우저, WiFi | 없음. 뷰어는 *board offline · stack unaffected*를 보이고 다시 붙는다 |
| control_board | 없음. 컨테이너의 루프가 3초 뒤 다시 띄우고, 새 보드가 모듈을 넘겨받는다 |
| 센서 모듈 (배터리 없음 등) | 보드에 degraded. 아래 사슬은 blocked, drive gate는 0을 낸다 |
| 상태 추정, 계획 | drive chain broken. gate가 아직 명령을 내보내면 빨간 경고 *commands still flowing* |
| 차 전원 | 다시 켜면 Docker가 컨테이너를 올리고 (`--restart unless-stopped`) 도구만 시작 |

## 5. 확인한 것 / 아직인 것 (unicorn3, 2026-11-25)

확인:

- 차 이미지에서 MicroStrain `/imu/data` 200 Hz (by-id 경로).
- 배터리 없이 VESC와 Mid-360은 degraded, gate는 0을 냄.
- 보드 재시작과 컨테이너 재시작 뒤 모듈 넘겨받기.
- 비콘으로 차 찾기, hotspot 전환, loopback DDS 격리.
- Pitwall과 보드가 macOS(aarch64-apple-darwin)용으로 컴파일됨 (`cargo check`; 링크와 실행은 Mac에서 아직).

아직:

- 배터리를 넣고 VESC(`/dev/VESC`), Mid-360(`/scan`)이 차 이미지에서 실제로 도는지.
- 받침대에서 저속 시험.
- `base_link → livox_frame` 측정.
- 실제 재부팅.
- 지도 만들기와 SLAM 위치 추정을 차에서 돌리기 (지금 자세는 바퀴 odometry).

## 6. 남겨 둔 것

- 차의 기존 conda(RoboStack) ROS 2와 ROS1 Noetic 환경은 건드리지 않았다. 새 구조가 배터리 시험까지 통과하면
  지울지 정한다.
- `cars/unicorn3/odom_relay.py`(Python)는 받침대 시험용 임시 다리다. SLAM 위치 추정이 차에서 돌면 뺀다.
