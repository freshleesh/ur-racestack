# Rust 이식 개선 기록

작성일 2026-11-07. 대상은 `unicorn-racing-stack`과 `creating_autonomous_car`의 직접 작성 코드입니다. Cartographer와 하드웨어 드라이버(urg, vesc, transport_drivers)는 C++로 남기고 토픽으로 연결합니다.
모든 수치는 같은 머신에서 원본을 직접 실행해 얻은 측정값입니다. 측정 중 다른 세션의 학습 작업 때문에 load average가 24~110이었으므로, 한 자리 차이보다는 범위를 보십시오.
근거는 대괄호 안의 `docs/reports/<파일>.md §절`과 `results/` 아래에 있습니다.

## 0. 한눈에 보기

| 항목 | 원본 (Python/C++) | Rust | 근거 |
|---|---|---|---|
| 전체 스택 CPU (ROS, 90 s 주행) | 452–485 % | 63–70 % → 정리 후 **44–47 %** | results/ros_bench, ros-cleanup §1 |
| 전체 스택 메모리 RSS | 약 3016 MB | 약 470–480 MB | results/ros_bench |
| 첫 behaviour 메시지까지 | 5.8–5.9 s | 3.3 s | results/ros_bench, cleanup_check |
| 주행 명령 간격 p99 / max | 약 23 / 27–45 ms | 20.1–20.2 / 20.4–21.1 ms (정리 후) | ros-cleanup §1 |
| 주행 결과 (랩타임, 상태 전이, 최고속, 최대 d) | 기준 | 동일 (랩 18.3 s, 최고속 8.11 m/s, 최대 \|d\| 1.35 m) | results/ros_opp, ros_scale |
| 0.7배속 상대차 벽 충돌 (ROS) | 1/10 | 2/10 (p = 1.0, 차이 없음) | results/ros_scale/SUMMARY.md |
| 전역 경로 생성 (map f) | 31.4–37.6 s, 459 MB | 1.45 s, 19 MB | unicorn-globalplan §4 |
| 원본에서 찾은 버그 | — | 모듈별 10~26개, 합계 약 150개 (§3) | 각 보고서 §5 |

정리하면 다음과 같습니다.
- **동작은 원본과 같습니다.** 모듈 단위로는 수치 오차 1e-11 이하의 패리티를 확인했고, 전체 스택에서도 같은 랩타임과 같은 상태 전이를 보였습니다.
- **자원 사용은 CPU 약 10분의 1, 메모리 약 6분의 1입니다.**
- **원본의 버그를 많이 찾았습니다.** 수정은 모두 기본값이 꺼진 `fix_*` 플래그 뒤에 두었습니다.
- **안전 게이트는 의도적으로 동작을 바꾼 유일한 부분입니다.**

## 1. 동작 동일성 (패리티)

원본 Python/C++ 코드를 그대로 실행해 만든 기준값(golden fixture)과 비교했습니다.

| 모듈 | 비교 결과 | 근거 |
|---|---|---|
| 시뮬레이터 (f110_gym) | 상태 4.4e-16, 스캔 3.6e-15. 45 s 폐루프 1e-14 | unicorn-sim tests, unicorn-stack tests |
| 파티클 필터, range_libc | 26만 개 광선 0개 차이. 필터 전체 재현 1.5e-14 | unicorn-pf §3 |
| 전역 경로 (IQP, 속도 프로파일) | 궤적 2.5e-8 m, 랩타임 3.0e-10 s. QP는 quadprog와 비트 동일 | unicorn-globalplan §3 |
| 회피 경로 플래너 6종 | 5.3e-15 ~ 2.3e-12 m. 주입한 변이 23개 중 22개 검출 | unicorn-planner §3 |
| 차선 변경 플래너 | 7.1e-14 | unicorn-overtake §3 |
| SQP 추월 플래너 | **해마다 패리티는 불가능**합니다. scipy SLSQP는 1e-15 입력 잡음에도 결과가 최대 2.04 m 달라집니다. 대신 실패율(319 대 316)과 경로 분포가 같은지 확인했습니다 | unicorn-overtake §3 |
| 인지 (detect.cpp, 추적기) | 1.1e-13 / 1.4e-13. ROS 위에서 2.8e-14 | unicorn-perception §3, §7 |
| GP 예측 | sklearn 대비 3.4e-10. 86개 학습 중 82개가 일치하고, 나머지 4개는 sklearn 스스로도 갈립니다 | unicorn-prediction §3 |
| 상태 머신 | 21,245 tick에서 불일치 0. 주입한 버그 21개 모두 검출 | unicorn-state-machine §3 |
| 유틸리티 (mux, estop 등) | 83,664개 조합 정확히 일치. ROS 점검 103/103 | unicorn-tools §3, §7 |

## 2. 성능

### 2.1 전체 스택 (ROS 2, 시뮬레이터)

- **CPU와 메모리:** 위 표와 같습니다. 원본에서는 `OpponentHalflap` 노드 하나가 sleep 없는 루프 때문에 CPU 92 %를 썼습니다.
- **정리 작업:**
  - `spin_once`의 대기 시간을 1 ms에서 100 ms로 늘렸습니다. 노드는 메시지와 타이머가 오면 바로 깨어나므로 지연은 변하지 않습니다.
  - 그 결과 쉬는 노드의 CPU가 1.5–2 %에서 0.6–0.75 %로 줄었습니다.
  - Ctrl-C로 종료할 때 25개 노드가 모두 정상 종료로 보고됩니다. 이전에는 모두 "process has died"였습니다. [ros-cleanup §1–2]

### 2.2 모듈별

| 모듈 | Rust 대 원본 | 근거 |
|---|---|---|
| 전역 경로 생성 | map f 1.45 s 대 31.4–37.6 s, 메모리 19 MB 대 459 MB | unicorn-globalplan §4 |
| 상태 머신 1 tick | 0.94–0.97 µs 대 31–38 µs (평균 약 32–40배) | unicorn-state-machine §4 |
| SQP / 차선 변경 | 약 50배 / 약 27배 | unicorn-overtake §4 |
| 회피 플래너 | 2.7배 ~ 86배 | unicorn-planner §4 |
| 장애물 검출 / 추적기 | C++ -O3 대비 약 2.8배 / 약 158배 | unicorn-perception §4 |
| GP 업데이트 | 중앙값 2.3–3.4배. CCMA 0.04 ms 대 22–28 ms | unicorn-prediction §4 |

### 2.3 Rust가 나아지지 않았거나 더 나쁜 부분

- **파티클 필터 단일 스레드:** C++ range_libc보다 3–4 % 느립니다(11.8 ms 대 11.4 ms). 대신 8스레드로 돌리면 1.6 ms이고, 25 ms 예산 안에 파티클 24,000개를 쓸 수 있습니다(원본 3,000개). [unicorn-pf §4]
- **모폴로지 opening:** cv2보다 5–13배 느립니다. 다만 전체 시간의 1 % 미만입니다. QP 풀이는 quadprog와 비슷합니다. [unicorn-globalplan §4]
- **GP RBF predict:** 더 느립니다(13.4–21.8 ms 대 9.5–11.1 ms). 표본이 800개쯤 되면 속도 이점이 사라집니다. [unicorn-prediction §4]
- **`global_velocity_planner`:** 자기 토픽을 초당 248–428개 메시지로 쏟아냅니다. 원본 추정치는 약 37개입니다. `fix_velocity_feedback` 플래그를 켜기 전에는 스택과 함께 돌리지 마십시오. [unicorn-tools §7]
- **ROS 수준에서 큰 차이가 없는 노드:** detect, GP, frenet 서버는 ROS 전체 스택에서 노드별 CPU 차이가 크지 않았습니다.

## 3. 원본에서 찾은 주요 버그

전체 목록은 각 보고서 §5에 있습니다. 여기서는 실제 주행이나 안전에 영향이 큰 것만 추렸습니다.

**안전**
- `simple_mux`에 자율주행 deadman이 없습니다. 버튼을 놓아도, 무선이 끊겨도, 스캔이 끊겨도 차가 멈추지 않습니다. [unicorn-tools §5, unicorn-safety]
- 조이스틱 축 값을 제한하지 않아 8.0 m/s, -1.2 rad 같은 명령이 나갈 수 있습니다. NaN도 그대로 통과합니다. [unicorn-tools §5]
- estop은 입력이 없으면 조용히 꺼집니다. CAC estop에는 `if True`가 들어 있습니다. [unicorn-tools §5]
- 저전압에서도 차가 멈추지 않습니다. [unicorn-state-machine §8]

**노드가 죽거나 시작하지 못함**
- `dynamic_avoidance`는 시작 시 ValueError로 실행되지 않습니다. [unicorn-planner §5]
- spliner는 `min`/`max`를 뒤바꿔 써서 노드가 죽습니다. [unicorn-planner §5]
- SQP가 결승선 근처에서 ValueError를 내고 타이머가 멈춥니다. 정상 주행 중에도 도달할 수 있는 경로입니다. [unicorn-overtake §5]
- 파티클 필터는 가중치가 모두 0이면 NaN에서 ValueError로 죽습니다. NumPy 2에서는 `np.product`가 없어 variant 0이 죽습니다. [unicorn-pf §5]
- range_libc에서 NaN을 int로 변환하는 것은 정의되지 않은 동작(UB)입니다. -ffast-math에서는 0 m로 읽히고, 그렇지 않으면 segfault가 납니다. 이때 광선의 2.3 %가 NaN이었습니다. [unicorn-pf §5]
- 전역 경로의 watershed fallback은 항상 죽습니다. IQP는 반복 제한이 없어 끝나지 않을 수 있습니다. [unicorn-globalplan §5]
- 지도 경로를 첫 번째 점(`.`)에서 자릅니다. 그래서 경로에 점이 있으면 지도를 못 읽습니다. 실제로 겪어서 확인했습니다. [unicorn-virtual §5]

**주행 품질**
- 상태 머신의 heading 검사가 heading이 아니라 `abs(d)`를 검사합니다. FTGONLY 상태에서 raceline을 발행합니다. ATTACK 상태에는 도달할 수 없습니다. [unicorn-state-machine §5]
- sector_tuner가 배율을 매번 다시 곱해 속도가 4.965 m/s에서 3.619 m/s로 떨어집니다. [unicorn-tools §5]
- 차선 변경 플래너가 예측값을 그 자리에서 바꿔 버리고, gap 평균의 분모가 틀렸습니다. [unicorn-overtake §5]
- GP 예측에서 분산 배열이 약 3 m 어긋나 있고, L-BFGS가 첫 단계에서 경계로 튀면 8.05 m/s의 평평한 속도 프로파일이 나옵니다. [unicorn-prediction §5]
- 파티클 필터 공분산이 6×6 행렬의 잘못된 칸에 쓰입니다. heading 평균이 원형 평균이 아닙니다. [unicorn-pf §5]
- 가상 인지에서 동적 장애물이 라이다에 보이지 않습니다. [unicorn-virtual §5]
- 지도 f의 `ot_sectors.yaml`이 모든 구간을 `ot_flag: false`로 두어, 이 지도에서는 추월이 일어나지 않습니다. 코드가 아니라 설정 문제입니다. [unicorn-planner §5]
- 전역 경로 계산에서 두 번째 IQP는 결과를 버리는데도 실행 시간의 절반을 씁니다. [unicorn-globalplan §5]

## 4. 수정 플래그와 측정 결과

**원칙:** 모든 수정은 기본값이 꺼진 `fix_*` 플래그 뒤에 있습니다. 끄면 원본과 같고, 테스트가 이전 궤적 해시를 고정해 이를 확인합니다. 켜려면 `ros2 launch unicorn_nodes race_sim.launch.xml fixes:=recommended`를 쓰고, 기본값은 `fixes:=none`입니다.

### 4.1 권장 세트 (`ros/config/fixes_recommended.yaml`)

| 플래그 | 측정 결과 |
|---|---|
| `fix_l1_lateral_limit` | 조향이 요구하는 횡가속을 타이어 접지 한계 mu·g(10.3 m/s²) 이하로 제한합니다. 프로세스 내 시험에서 0.7배속 충돌이 **7/10에서 0/10**으로, 14개 시나리오 전체로는 8/140에서 0/140으로 줄었습니다. raceline 주행은 비트 단위로 동일합니다. **하지만 ROS 스택에서는 2/10 대 2/10으로 개선되지 않았습니다.** [unicorn-stack-race §7.4, §7.8] |
| `fix_sector_compounding` | 배율 0.9에서 평균 랩이 20.47 s에서 20.34 s로 줄었습니다. 배율 1.0에서는 동일합니다. |
| `fix_lap_accumulators` | 랩 통계만 바로잡습니다. 주행에는 영향이 없습니다. |

### 4.2 오프라인 도구

`fix_skip_second_iqp`(전역 경로 생성)는 CPU를 43–48 % 줄이고 출력 JSON은 바이트 단위로 같습니다. **켜는 것을 권장합니다.** [unicorn-globalplan §8]

### 4.3 효과는 있지만 권장하지 않음 (대가가 있음)

- **`fix_lane_gap_average`**
  - 중단되는 추월 시도가 크게 줄고(60 %에서 19.8회 → 11.9회) 추월이 늘었습니다.
  - 하지만 혼자 켜면 0.7배속에서 충돌이 10/10이 됩니다. 조향 제한과 함께 켜면 충돌은 0이지만 최소 간격이 줄었습니다.
- **`fix_ttl_dynamic`**
  - 추적 id가 바뀌는 횟수가 13.6회에서 3.8회로 줄었습니다.
  - 대신 유령 트랙 때문에 잘못된 TRAILING/OVERTAKE 진입이 생깁니다.
- **`fix_l1_brake_rate`:** 랩이 18.27 s에서 18.19 s로 빨라지지만 충돌은 7/10에서 9/10으로 늘었습니다.
- **`fix_sqp_desired_dd`:** 기록된 입력으로 시험하면 오히려 나빠지고(성공 152회 → 141회), 폐루프에서는 차이가 없습니다.

### 4.4 측정 가능한 효과가 없음

- **원래 문제 상황이 이 시나리오에서 일어나지 않음:**
  - `fix_heading_check`
  - `fix_sqp_wrap`: 이 오류가 실제 주행 중 한 번도 발생하지 않았습니다.
- **해당 출력을 읽는 노드가 없거나 출력이 그대로임:** `fix_invalid_position`, `fix_static_flag`, `fix_waypoint_sync`, `fix_recovery_smooth`
- **모듈 단위 지표는 크게 좋아졌지만 레이스 지표에는 나타나지 않음:**
  - GP 플래그 4개: 네 개를 함께 켜면 예측 속도 RMSE가 0.975에서 0.235로 줄었습니다. [unicorn-prediction §8]
- **파티클 필터 플래그:**
  - `fix_pf_nan_as_max`: 위치 RMSE를 44.6 mm에서 37.7 mm로 줄였습니다(p = 4e-7).
  - 레이스 시나리오는 실제 위치를 그대로 쓰기 때문에 레이스 효과는 측정하지 않았습니다.
  - 모든 PF 플래그를 켜면 전역 초기화 수렴이 느려지므로 다시 확인해야 합니다. [unicorn-pf §8]

### 4.5 안전 게이트 (`drive_gate`, 의도된 동작 변경)

| 상황 | 원본 `simple_mux` | `drive_gate` |
|---|---|---|
| 자율주행 버튼을 놓음 | 멈추지 않음 | 0.00 s 만에 정지 |
| 무선 끊김 | 멈추지 않음 | 0.48 s |
| 제어기 멈춤 | 0.98 s | 0.18 s |
| 오래된 stamp | 1.48 s | 0.18 s |
| 스캔 끊김 | 멈추지 않음 | 0.18 s |
| NaN 명령 | 200개 그대로 출력 | 0개 |
| 50 m/s 명령 | 50.00 m/s 출력 | 10.00 m/s로 제한 |

정상 주행에서는 두 mux의 출력이 같습니다. 단, 실제 차에서는 아직 실행하지 않았습니다. [unicorn-safety]

## 5. 충돌 원인 분석

**프로세스 내 시험의 충돌 경로:**
1. 0.7배속 상대차를 추월하다가 7 m/s, 라인에서 1.2 m 벗어난 상태에서 OVERTAKE가 중단됩니다.
2. 경로가 곡률이 큰 복귀 스플라인으로 바뀌고, 속도 명령이 한 번에 7.4 m/s에서 3.4 m/s로 떨어집니다.
3. L1의 곡률 항 때문에 전방 주시 거리가 2.5 m에서 최솟값 0.7 m로 줄어듭니다.
4. 그러면 조향이 36 m/s²의 횡가속을 요구합니다. 접지 한계는 약 10 m/s²입니다.
5. 시뮬레이터 타이어는 선형이라 포화하지 않고, 강한 제동에서 요(yaw) 운동이 불안정해져 차가 스핀합니다.

**0.53 rad 조향 명령은 원인이 아닙니다.** 스핀이 시작된 뒤에 나오는 역조향입니다. [unicorn-stack-race §7.4]

**ROS 스택의 충돌은 원본에도 있는 문제입니다.**
- Python 1/10, Rust 2/10이고, 모두 같은 지점(약 111 s)에서 OVERTAKE/TRAILING이 반복 전환된 뒤에 났습니다. 이식 때문에 생긴 회귀가 아닙니다.
- 조향 제한 플래그를 켠 상태에서 기록한 ROS 충돌 하나는 다른 종류였습니다. 경로 이탈 감속(2 m/s) 중 2–4 m/s로 좌우로 흔들리다 오른쪽 벽에 부딪혔고, 이를 겨냥한 플래그는 아직 없습니다.
- 프로세스 내 시험(7/10)과 ROS(1–2/10)의 차이는 주로 상대차를 둔 위치(12 m 대 25 m) 때문입니다. 25 m로 맞추면 프로세스 내 시험도 3/10입니다. [unicorn-stack-race §7.5]

## 6. 바뀐 점과 호환성

- **메시지 패키지:** `f110_msgs`를 `ur_msgs`로 바꿨습니다. 필드는 같습니다.
  - DDS 타입 이름이 바뀌므로 원본 Python 노드와는 이 토픽들을 주고받을 수 없고, 스택은 통째로 Python이든 Rust든 하나로 돌려야 합니다.
  - 표준 메시지 토픽(`/scan`, `/odom`, `/drive`)은 그대로 호환됩니다.
  - Universal Robots의 `ur_msgs` 패키지와 이름이 겹치므로, 같은 환경에 설치하면 충돌합니다. [docs/NODES.md]
- **구조:** ROS 없는 순수 Rust 크레이트와 얇은 ROS 2 노드 50개로 나눴습니다. 토픽 이름, 노드 이름, 파라미터 파일은 원본과 같습니다.
- **원본 디렉터리:** `unicorn-racing-stack/`과 `creating_autonomous_car/`는 수정하지 않았습니다.
- **`creating_autonomous_car`의 TODO 뼈대:** 원본에 구현이 없어서 Pure Pursuit, Gap Follow, Wall Follow, EStop을 새로 작성했습니다. 비교할 기준이 없으므로 패리티는 없습니다.

## 7. 검증하지 못한 것

- **실제 차량:**
  - 라이다, VESC, ELRS, 키보드, 안전 게이트 모두 시뮬레이터에서만 확인했습니다.
  - 게이트의 `max_steering` 0.53 rad는 서보 한계(약 0.387 rad)보다 큽니다.
- **지도와 시뮬레이터:** 지도 f, f_ot와 선형 타이어 모델 하나만 썼습니다. 실제 mu를 모르므로 `fix_l1_lateral_limit`의 값은 차에서 다시 맞춰야 합니다.
- **원본 폐루프 비교:** ROS 스택 수준(정지, 이동, 감속 상대차)에서만 원본을 폐루프로 비교했습니다. 프로세스 내 레이스 시나리오의 수정 효과는 Rust에서만 측정했습니다.
- **통계적 한계:** 약 200개 비교를 p < 0.05로 판정했으므로 우연히 유의하게 나오는 칸이 10개 안팎 있을 수 있습니다.
- **수정 플래그를 시험할 입력:** GP, SQP wrap, 추적 관련 플래그는 원래 문제가 되는 입력이 이 시나리오에서 거의 나오지 않아 충분히 검증하지 못했습니다.
- **ROS에서 아직 시험하지 않음:** `fix_lane_gap_average`와 조향 제한의 조합, 제동률과 조향 제한의 조합.

## 8. 결정이 필요한 것

1. **실제 차에서 운용하는지:** 그렇다면 원본 Python의 deadman 문제도 고쳐야 합니다.
2. **`fix_l1_lateral_limit`을 권장 세트에 둘지:** 대가가 없고 프로세스 내 스핀을 막지만, ROS에서는 개선되지 않았습니다. 현재는 넣어 두고 그 사실을 주석에 적어 두었습니다.
3. **상태 머신 동작:** START 진입 조건의 속도 기준과 저전압 정지 여부.
4. **map_test의 `safety_width`:** 커밋된 결과는 yaml 값 1.0이 아니라 0.6일 때만 재현됩니다.
5. **`fix_velocity_feedback`:** `global_velocity_planner`를 스택과 같이 돌리려면 이 플래그를 켜야 합니다.
6. **라이선스:** `unicorn-racing-stack`에는 최상위 LICENSE가 없습니다. ForzaETH predictive-spliner에도 LICENSE 파일이 없으므로, 공개하기 전에 확인이 필요합니다. [docs/zoo/SURVEY.md]
