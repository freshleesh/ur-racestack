<!-- ur-header:start -->
<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-dark.png">
    <img src="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-light.png" alt="UNICORN Racing" width="150">
  </picture>
</p>

<h1 align="center">racestack</h1>

<p align="center"><b>UNICORN Racing's 1/10 autonomous racing stack, in Rust</b></p>

<p align="center">
  <img alt="license: MIT" src="https://img.shields.io/badge/license-MIT-2ED47A?style=flat-square">
  <img alt="Rust: stable" src="https://img.shields.io/badge/Rust-stable-B7410E?style=flat-square&logo=rust&logoColor=white">
  <img alt="ROS 2: Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white">
  <img alt="tests: 522" src="https://img.shields.io/badge/tests-522-FFD166?style=flat-square">
  <img alt="lap (map f): 18.5 s" src="https://img.shields.io/badge/lap%20(map%20f)-18.5%20s-FF5C6C?style=flat-square">
</p>

<p align="center"><a href="README.md">English</a> · <b>한국어</b></p>

<p align="center"><sub><b>racestack</b> · <a href="https://github.com/unicorn-racing/ur-pit">ur-pit</a> · <a href="https://github.com/unicorn-racing/lidar2d-slam">lidar2d-slam</a> · <a href="https://github.com/unicorn-racing/sim">sim</a> · <a href="https://github.com/unicorn-racing/sim-assets">sim-assets</a> · <a href="https://github.com/unicorn-racing/sim2real">sim2real</a> · <a href="https://github.com/unicorn-racing/docs">docs</a></sub></p>

<p align="center">
  <img src="docs/img/race.gif" alt="racestack overtaking on the built-in simulator, seen in UR Pitwall" width="100%">
</p>

<p align="center"><sub>built-in simulator, map <code>f</code>: localization, planner, overtaking and the state machine, replayed in UR Pitwall</sub></p>

<table>
<tr>
<td width="33%" valign="top">

**🏎️ Same topics, less CPU**<br>
Drop-in for the lab's ROS 2 stack: same topics and config files, the Python/C++ nodes rewritten in Rust. Whole-stack CPU 452-485 % → 44-47 % (<code>docs/IMPROVEMENTS_ko.md</code>).

</td>
<td width="33%" valign="top">

**🧩 Crates first**<br>
Planning, control, localization, perception and prediction are plain Cargo crates; ROS 2 is a thin layer on top.

</td>
<td width="33%" valign="top">

**🛡️ Fail-closed**<br>
A drive gate between the controller and the motor: no deadman, stale inputs or no pad → zero command.

</td>
</tr>
</table>

<!-- ur-header:end -->


UNICORN Racing의 1/10 자율주행 레이싱 스택을 Rust로 옮긴 것이다. 연구실 스택
[`HMCL-UNIST/unicorn-racing-stack`](https://github.com/HMCL-UNIST/unicorn-racing-stack)(ROS 2, Python/C++)의 노드를 같은 토픽,
같은 설정 파일로 대신한다. 알고리즘은 ROS에 기대지 않는 Cargo 크레이트(`crates/`)이고, ROS 2 노드(`ros/`)는 그 위의 얇은 층이다.

## 저장소 구성

| 경로 | 내용 |
|---|---|
| `crates/` | 알고리즘 크레이트 (Cargo 워크스페이스). 아래 표 |
| `crates/unicorn-slam/` | submodule [`lidar2d-slam`](https://github.com/unicorn-racing/lidar2d-slam): 2D 라이다 SLAM과 위치 추정 (Cartographer 2D 포팅) |
| `pitwall/` | submodule [`ur-pit`](https://github.com/unicorn-racing/ur-pit): 레이스 뷰어 UR Pitwall과 텔레메트리 규약 (자기 Cargo 워크스페이스) |
| `ros/` | ROS 2 Jazzy 노드(r2r), launch 파일, 빌드 스크립트. Docker 안에서 빌드한다 |
| `docker/` | 빌드·실행 이미지 `unicorn-rust:jazzy` (ROS 2 Jazzy + Rust) |
| `baseline/` | 원래 스택과 같은 값을 내는지 비교하는 fixture와 생성 스크립트 |
| `zoo/` | 알고리즘 동물원 (같은 슬롯 뒤에 여러 제어기·플래너) |
| `docs/` | 노드 목록(`NODES.md`), 옮긴 기록(`PORTING.md`), 고친 것(`FIXES.md`) |

| 크레이트 | 내용 |
|---|---|
| `unicorn-core` | 공용 수학, 스플라인, 웨이포인트, Frenet 변환 |
| `unicorn-sim` | F1TENTH 시뮬레이터 (단일 트랙 동역학, 2D 라이다, 충돌) |
| `unicorn-pf` | 파티클 필터 위치 추정 |
| `unicorn-perception` | 라이다 장애물 검출, 상대 차 추적 |
| `unicorn-prediction` | 상대 차 궤적 예측 (GP) |
| `unicorn-globalplan` | 지도에서 레이스라인(`global_waypoints.json`) 만들기 |
| `unicorn-planner`, `unicorn-overtake` | 지역 경로 계획, 추월 |
| `unicorn-state-machine`, `unicorn-control` | 상태 기계, L1/순수추종 제어기 |
| `unicorn-next` | 차세대 운전기 (속도 프로파일, 하나의 플래너, 안전 필터) |
| `unicorn-safety` | 명령과 구동기 사이의 fail-closed 게이트 |
| `unicorn-virtual`, `unicorn-stack`, `unicorn-bench`, `unicorn-zoo*`, `unicorn-tools` | 시뮬레이터 브리지, 통합, 벤치마크, 도구 |

## 설치와 실행

### 에이전트로

아래 글을 코딩 에이전트(Claude Code, Codex, Gemini CLI 등)에 붙여 넣는다.

```text
Clone https://github.com/unicorn-racing/racestack and read its README.md.
Set it up on this machine following "Install and run → By hand":
clone the original stack next to it, build the crates and the ROS 2 nodes in Docker.
Check it with the 60-second built-in simulator run on map f (ros/run_scenario.py)
and report lap_times_s from scenario.json.
Ask before using sudo.
```

에이전트는 두 저장소를 받아 같은 상위 폴더에 두고, 크레이트와 Docker 이미지, ROS 2 노드를 빌드한 뒤 내장 시뮬레이터를 60초 돌린다.
끝나면 폴더 배치가 아래 "직접"의 것과 같은지, `scenario.json`의 `lap_times_s`가 지도 `f`에서 약 18.5초인지 본다.

### 직접

#### 받기

**원래 스택을 옆에 둔다.** 지도, 설정(`stack_master`), 일부 메시지 패키지를 원래 스택에서 읽는다. 폴더 이름은 `unicorn-rs`로 한다.
스크립트가 `/work/unicorn-rs`와 `/work/unicorn-racing-stack`을 가정한다.

```bash
mkdir -p ~/unicorn_rust_project && cd ~/unicorn_rust_project
git clone --recurse-submodules -b v0.1.0-beta https://github.com/unicorn-racing/racestack.git unicorn-rs
git clone https://github.com/HMCL-UNIST/unicorn-racing-stack.git
git -C unicorn-racing-stack checkout 8ce1ea5     # v0.1.0-beta를 확인한 원래 스택의 커밋
```

두 폴더 모두 **진짜 폴더**여야 한다(symlink 아님). `docker/run.sh`가 두 폴더의 상위 폴더를 컨테이너의 `/work`로 붙이기 때문이다.

```
unicorn_rust_project/
├── unicorn-rs/               ← 이 저장소
└── unicorn-racing-stack/     ← 원래 스택 (지도, stack_master 설정, 메시지)
```

#### 빌드

알고리즘 크레이트 (호스트, Rust stable):

```bash
cd unicorn-rs
cargo build --release
cargo test --workspace        # debug에서는 오래 걸린다 (32코어에서 16 jobs로 컴파일 포함 약 20분)
```

시험 가운데 원래 스택(`../unicorn-racing-stack`)의 설정과 지도를 읽는 것이 있다. 위의 폴더 배치가 아니면 컴파일부터 실패한다.

알려진 실패 (v0.1.0-beta, 시험 522개 가운데 4개):

| 시험 | 까닭 |
|---|---|
| `unicorn-next` `behaviour`: `lattice_passes_a_slow_car_on_a_wide_straight`, `lattice_stops_when_the_corridor_is_blocked` | debug 빌드의 정수 넘침 검사 (`src/world.rs:320`) |
| `unicorn-planner` `golden_planner::nothing_panics_on_bad_input` | debug 빌드의 정수 넘침 검사 (`src/recovery.rs:232`) |
| `unicorn-planner` `golden_planner::local_yaml_loads_the_values_the_launch_uses` | 저장소에 없는 옆 폴더 `../creating_autonomous_car`를 읽는다 |

ROS 2 노드 (Docker. 호스트에 ROS가 필요 없다):

```bash
docker build -t unicorn-rust:jazzy docker/
docker/run.sh ros/install.sh  # 메시지 패키지, 노드 빌드, ros/.install에 ament prefix
# SLAM 노드(slam_node): 따로 빌드해 target/slam-ros/prefix에 둔다. race_sim_slam.launch.xml과 Isaac의 SLAM 실행이 쓴다
docker/run.sh env CARGO_TARGET_DIR=/work/unicorn-rs/target/slam-ros bash ros/slam_install.sh
```

`docker/run.sh`의 환경 변수: `UR_IMAGE`(이미지 이름, 기본 `unicorn-rust:jazzy`), `CARGO_BUILD_JOBS`(빌드 병렬 수, 주면 컨테이너에 넘긴다), `ROS_DOMAIN_ID`(기본 77).

#### 돌리기

내장 시뮬레이터에서 한 판 (창 없이, 60초):

```bash
docker/run.sh python3 ros/run_scenario.py --duration 60 --out /work/unicorn-rs/scenario.json --args map:=f
```

결과는 화면과 `scenario.json`(`lap_times_s`, 토픽 주기, CPU)에 나온다. 지도 `f`에서 랩 약 18.5초다.
`docker/run.sh`는 위 폴더(`unicorn_rust_project/`)를 컨테이너의 `/work`에 붙이므로, 결과 경로는 `/work/...`로 준다.

RViz나 UR Pitwall로 보기: `ros/view_race.sh --help`.
Isaac Sim 시뮬레이터 위에서 돌리기: [`unicorn-racing/sim`](https://github.com/unicorn-racing/sim)의 TUTORIAL 2부.

## 라이선스

이 저장소의 코드는 MIT다(`LICENSE`). submodule은 각자의 라이선스를 따른다: `crates/unicorn-slam`(lidar2d-slam)은 Cartographer를 옮긴 코드가 있어 Apache-2.0, `pitwall`은 MIT(글꼴은 SIL OFL).
