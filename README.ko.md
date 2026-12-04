<!-- ur-header:start -->
<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-dark.png">
    <img src="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-light.png" alt="UNICORN Racing" width="150">
  </picture>
</p>

<h1 align="center">ur-racestack</h1>

<p align="center"><b>UNICORN Racing's 1/10 autonomous racing stack, in Rust</b></p>

<p align="center">
  <img alt="license: MIT" src="https://img.shields.io/badge/license-MIT-2ED47A?style=flat-square">
  <img alt="Rust: stable" src="https://img.shields.io/badge/Rust-stable-B7410E?style=flat-square&logo=rust&logoColor=white">
  <img alt="ROS 2: Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white">
  <img alt="tests: 522" src="https://img.shields.io/badge/tests-522-FFD166?style=flat-square">
  <img alt="lap (map f): 18.5 s" src="https://img.shields.io/badge/lap%20(map%20f)-18.5%20s-FF5C6C?style=flat-square">
</p>

<p align="center"><a href="README.md">English</a> · <b>한국어</b></p>

<p align="center"><sub><b>ur-racestack</b> · <a href="https://github.com/unicorn-racing/ur-pit">ur-pit</a> · <a href="https://github.com/unicorn-racing/lidar2d-slam">lidar2d-slam</a> · <a href="https://github.com/unicorn-racing/sim-isaac">sim-isaac</a> · <a href="https://github.com/unicorn-racing/sim-assets">sim-assets</a> · <a href="https://github.com/unicorn-racing/sim2real">sim2real</a> · <a href="https://github.com/unicorn-racing/docs">docs</a></sub></p>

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
| `stack/` | 노드가 읽는 데이터: 트랙 지도, 차량·계획·제어 설정 (연구실 스택에서 가져옴) |
| `cars/` | 차마다 폴더 하나: ur-pit 설정, 센서 launch, 지도, 프리셋 |
| `bin/ur` | 차 명령: `ur up`, `ur down`, `ur password-reset`, `ur deploy`, `ur build` |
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
https://github.com/unicorn-racing/ur-racestack 을 submodule과 함께 받고 README.ko.md를 읽은 뒤 "설치와 실행 → 직접"을 따라
설치하라. 지도 f에서 60초 시뮬레이터 주행으로 확인하고 lap_times_s를 알려 달라. sudo를 쓰기 전에는 먼저 물어보라.
```

지도 `f`에서 랩이 약 18.3초면 정상이다.

### 직접

#### 받기

```bash
git clone --recurse-submodules https://github.com/unicorn-racing/ur-ur-racestack.git unicorn-rs
cd unicorn-rs
```

필요한 것은 모두 이 저장소에 있다(트랙 지도와 설정은 `stack/`, 메시지 패키지는 `ros/msgs/`). 컨테이너 안의 경로는 `/work/unicorn-rs`다.

#### 빌드

알고리즘 크레이트 (호스트, Rust stable):

```bash
cargo build --release
cargo test --workspace        # debug에서는 오래 걸린다 (32코어에서 16 jobs로 컴파일 포함 약 20분)
```

debug 빌드에서만 실패하는 시험(정수 넘침 검사): `unicorn-next` `behaviour`의 lattice 시험 2개, `unicorn-planner`
`golden_planner::nothing_panics_on_bad_input`. `cargo test --release`에서는 통과한다.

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
`docker/run.sh`는 이 저장소를 컨테이너의 `/work/unicorn-rs`에 붙이므로, 결과 경로는 `/work/...`로 준다.

RViz나 UR Pitwall로 보기: `ros/view_race.sh --help`.
Isaac Sim 시뮬레이터 위에서 돌리기: [`unicorn-racing/sim-isaac`](https://github.com/unicorn-racing/sim-isaac)의 TUTORIAL 2부.

### 실차에서, ur-pit과 함께

차는 이미지 하나(`docker/Dockerfile.car`: 조직 fork에 고정한 드라이버, ROS 2 Jazzy, Caddy)로 돌고, RViz와 rqt 대신 브라우저의
[ur-pit](https://github.com/unicorn-racing/ur-pit)을 씁니다: 모듈 켜고 끄기, ROS 토픽, 그래프, 파라미터와 프리셋, 백, 지도,
터미널, E-STOP.

```bash
bin/ur install && ur password-reset && ur up      # 차에서: https://<차>.local/ 의 ur-pit, 켤 때마다 자동 시작
ur deploy <user>@<차> --build                     # 노트북에서: 인터넷 없이 코드를 차로 (먼저 ur fetch)
```

차 설정, 센서, 첫 주행 체크리스트: [cars/unicorn3/](cars/unicorn3/README.md). 대회장에서 지도 만들기(저장, 정리, 레이스라인):
[docs/MAPS.ko.md](docs/MAPS.ko.md). 구조: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), 미들웨어: [docs/DDS.md](docs/DDS.md),
지연: [docs/LATENCY.md](docs/LATENCY.md).

## 라이선스

이 저장소의 코드는 MIT다(`LICENSE`). submodule은 각자의 라이선스를 따른다: `crates/unicorn-slam`(lidar2d-slam)은 Cartographer를 옮긴 코드가 있어 Apache-2.0, `pitwall`은 MIT(글꼴은 SIL OFL). 다른 프로젝트에서 온 것(ForzaETH race_stack, 연구실 스택): [NOTICE.md](NOTICE.md).
