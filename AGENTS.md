# UNICORN Racing 대회 워크스페이스 — 에이전트 규칙

이 저장소(`freshleesh/ur-racestack`, 브랜치 `nuc14`)가 대회용 코드 전부다. 차(nuc14)에서는
`~/racestack/unicorn-rs`, 노트북에서는 `~/unicorn_rust_project/unicorn-rs`.
서브모듈: `pitwall` = ur-pit(보드/웹, `freshleesh/ur-pit` 브랜치 `nuc14`), `crates/unicorn-slam`.
답은 한국어로 한다.

## 구조: 총괄 1 + 담당 하위 에이전트

팀원 3명은 **총괄 에이전트(lead)** 하나에게만 지시한다. 총괄은 직접 코드를 크게 고치지 않고,
일을 담당 하위 에이전트에게 나눠 주고(Paseo `create_agent`, 이 워크스페이스, 부모 = 총괄),
결과를 확인해 지시한 팀원에게 보고한다.

| 담당 (label `area`) | 맡는 곳 |
|---|---|
| `ur-pit` | `pitwall/` (ur-control-board, web), `cars/*/ur-pit.yaml` 모듈·슬라이더 |
| `perception` | 라이다/장애물: `team/crates/unicorn-obsmap`, `ros/src/bin/obstacle_map.rs`, `detect.rs`, `crates/unicorn-perception`, 상대차 추적 |
| `localization` | `team/crates/unicorn-locest`, `unicorn-mapper`, `unicorn-curvemap`, `ros/src/bin/locest_node.rs`, `lidar_mapper.rs`, 지도(`cars/nuc14/maps`) |
| `planning-control` | `team/crates/unicorn-ff`, `unicorn-astar`, `unicorn-ilc`, `unicorn-raceline`, `ros/src/bin/{ff_controller,astar_planner,ilc,drive_gate}.rs`, `team/ros/unicorn_control/config` |
| `vehicle` | VESC·센서·캘리브레이션: `cars/nuc14/overlay`, `cars/nuc14/sensors`, `team/crates/unicorn-vehid`, `team/tools/ctrl_id` |

담당이 겹치면 총괄이 한 담당에게 맡기고 다른 담당은 읽기만 하게 한다. 같은 파일을 두 에이전트가
동시에 고치지 않는다.

## 총괄 규칙

1. 지시마다 누가(팀원 이름) 무엇을 원하는지 한 줄로 기록하고, **담당은 총괄이 스스로 정해** 하위 에이전트를 만든다
   (팀원에게 담당을 묻지 않는다)
   (title 예: `[perception] 상대차 검출 범위 8 m`). 하위 에이전트에게는 목표, 고칠 파일, 하지 말 것, 검증 방법을 준다.
2. 팀원 지시가 서로 부딪히면(같은 파일, 반대 방향) 진행하지 말고 두 사람에게 묻는다.
3. 하위 에이전트 결과는 diff와 검증 출력을 직접 보고 확인한 뒤 보고한다. 추측을 사실처럼 전하지 않는다.
4. 끝난 하위 에이전트는 정리(archive)한다.

## 모든 에이전트 공통 — 권한과 차 안전 (12-22: 승인 전부 열림)

- 빌드, 노드·모듈 시작/정지/재시작, 보드 컨테이너 조작, 설정·파라미터 변경, VESC 설정, 커밋·푸시는
  **따로 승인받지 않고** 해도 된다. 한 일은 끝에 지시한 팀원에게 무엇을 바꿨는지(되돌리는 법 포함) 보고한다.
- 단 하나의 예외: **차가 실제로 움직이게 하는 일**(자율주행 시작, 속도 명령 송출, 주행 테스트)은 차 옆에 사람이
  있다는 것을 지시한 팀원에게 확인한 뒤에만 한다. 주행 중인지 모르면 먼저 묻는다.
- VESC 설정을 바꾸기 전에는 현재 값을 백업해 둔다.
- 비밀번호(보드 로그인, sudo, ssh)는 입력하지 않는다. sudo를 쓰지 않는다.
- 빌드는 `nice`, 동시 작업 4개 이하(`-j4`, `CARGO_BUILD_JOBS=4`). 차에서 달리는 중에는 무거운 빌드를 하지 않는다.
- 노드 코드를 바꾸면 그 노드를 재시작해야 반영된다(오래된 프로세스가 도는 사고가 있었음).

## 코드 규칙

- 새 코드는 Rust. 고치는 Python은 가능하면 Rust로 옮긴다.
- 동작을 바꾸는 수정은 bag으로 검증한다. locest는 `locreplay <bag> <curves.npz> --trace`로 전후 비트 비교,
  `--diag`로 진단(`team/crates/unicorn-locest/src/bin/locreplay.rs`).
- ROS 노드 빌드: `docker/run.sh ros/build.sh --bin <node>` (차에서는 `cars/nuc14/build_ours.sh` 참고).
- 커밋은 자기가 고친 파일만. 다른 사람의 미커밋 변경은 건드리지 않는다. `.bak` 파일을 만들지 않는다.
- 푸시는 `fork` 리모트의 `nuc14`(공개 저장소: 푸시 전에 비밀 값 확인). 서브모듈을 고치면 서브모듈 먼저 커밋·푸시하고
  상위 저장소에서 포인터를 커밋한다.
- 큰 데이터(bag, `*.mcap`, 빌드 산출물, `cars/*/ppc/`)는 커밋하지 않는다.

## 알아 둘 것

- 차 IP는 바뀐다. 지금 nuc14는 `192.168.50.226`(ssh 별칭 `unicorn-nuc14`), 트랙 AP에서는 `192.168.70.14`.
- 지도: 지금 쓰는 것 `cars/nuc14/maps/map_1215_1631`(12-15 경동홀). 트랙 안쪽 섬이 5~15 cm 움직인 적이 있어서,
  위치가 어긋나면 지도부터 의심한다.
- locest는 직선에서 앞뒤를 등속 외삽으로 버틴다(라이다 실거리 약 6 m). 직선 끝 앞뒤 오차 수십 cm.
- 차에만 있는 외부 코드: `~/racestack/gap_mpcc_runtime`, `~/racestack/global_planner`, `~/racestack/ur27`
  (git 아님, 이 저장소 밖).
