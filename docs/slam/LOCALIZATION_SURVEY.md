# 레이싱 로컬라이제이션은 추정기가 아니라 '기억'과 '오도메트리'에서 갈린다

F1TENTH급 1:10 레이싱카의 2D 라이다 로컬라이제이션에서 성패를 가르는 변수는 "필터냐 그래프냐"가 아니다. 결정적인 변수는 두 가지다. 첫째는 **최근 관측을 기억하는 단기 지도(local submap, rolling buffer, short-term map)를 가졌는가**이고, 둘째는 **오도메트리 prior를 얼마나 신뢰하고 그것이 틀렸을 때 어떻게 버티는가**이다. 문헌상 가장 직접적인 비교는 시뮬레이션 사무실 환경이다. 여기서 지도와 실제가 중간 정도 어긋나면 AMCL의 오차가 8.5 cm에서 33.7 cm로 커졌지만 Cartographer pure localization은 7.2 cm를 유지했다. 반면 어긋남이 심해지면 Cartographer는 잘못된 data association 때문에 모든 실행에서 실패했다 ([Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443)). 실차 레이싱에서는 방향이 반대로 나타났다. 테이프로 그립을 낮춰 휠 슬립을 유도하자 Cartographer의 횡오차는 6.86 cm에서 11.43 cm로 67% 늘었고, 정적 지도 particle filter인 SynPF는 8.22 cm에서 7.69 cm로 거의 변하지 않았다 ([Lim et al. 2024](https://arxiv.org/html/2401.07658v3)). 따라서 "정적 지도 필터는 지도 변화에 취약하고 로컬 매핑 프론트엔드를 가진 그래프 SLAM이 더 견고하다"는 가설은 **조건부로만 맞다**. 그래프 방식이 얻는 이점은 단기 기억에서 오고, 대가로 오도메트리 prior 의존성과 자기유사 트랙에서의 잘못된 frozen-map constraint 위험을 떠안는다. 프로젝트 자체 예비 결과도 같은 그림을 보여준다. 오도메트리를 끈 Cartographer는 직선 출발에서 12회 중 6–9회 위치를 잃었고, 자기유사 직선에서는 1.4–1.9 m 앞의 잘못된 constraint 때문에 1.3 m 포즈 점프가 났다. 이 보고서의 권고는 Rust로 **고정 지연(fixed-lag) factor graph 로컬라이저**를 만드는 것이다. 구성 요소는 슬립을 인지하는 오도메트리·자이로 factor와 온라인 스케일 추정, 로컬 서브맵 front end, 퇴화(degeneracy)를 반영한 비등방 공분산의 frozen-map factor, 그리고 along-track 모호성을 명시적으로 다루는 constraint gating이다.

## 다섯 계열을 '무엇을 기억하고 무엇으로 예측하는가'로 정리한다

모든 방법은 두 축으로 정리하면 비교가 쉬워진다. 한 축은 관측을 무엇에 맞추는가로, 정적 지도, 최근 스캔·서브맵, 학습된 지도 중 하나다. 다른 축은 다음 포즈를 무엇으로 예측하는가로, 오도메트리 변위, 속도 적분, 등속 모델, 자이로 중 하나다. 필터 계열(MCL/AMCL/SynPF)은 정적 지도와 단일 스캔으로 가중치를 매기고, 다중 가설을 particle로 유지한다. 스캔 매칭 계열(CSM, Hector, NDT, ICP, KISS-ICP, LaMa)은 단일 가설 국소 최적화기로, prior 주변에서 지도와의 정합을 최적화한다. 그래프 계열(Cartographer, slam_toolbox, sliding window)은 스캔 매칭 front end에 최근 관측의 기억과 frozen map과의 constraint를 더한 최적화다. 학습 계열은 대부분 관측 모델이나 지도만 신경망으로 바꾼다. Lifelong 계열은 추정기와 독립적으로 지도 자체를 시간에 따라 갱신한다.

8 m/s와 40 Hz라는 조건은 모든 계열에 같은 물리적 압력을 준다. 스캔 한 번에 차량은 0.2 m를 움직인다. Hokuyo의 25 ms 스윕 동안에도 최대 0.2 m가 이동하고, 3 rad/s 요레이트라면 4.3°가 회전한다. 이 회전은 5 m 거리에서 약 0.37 m의 끝점 왜곡에 해당한다 ([Walsh & Karaman](https://arxiv.org/pdf/1705.01167), [KISS-ICP](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)). 이 값은 보고된 5–10 cm 정확도 수준보다 훨씬 크다. 그런데 F1TENTH 로컬라이저 논문 중 deskew 효과를 측정한 것은 하나도 없다. 0.2 m/scan이라는 수치는 기본 파라미터와도 맞물린다. nav2 AMCL의 `update_min_d` 0.25 m, Cartographer `motion_filter.max_distance_meters` 0.2 m, slam_toolbox의 `minimum_travel_distance` 0.5 m가 모두 이 근처라서, 고속에서는 사실상 매 스캔 또는 2–3 스캔마다 갱신이 일어난다 ([nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp), [trajectory_builder_2d.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/trajectory_builder_2d.lua), [slam_toolbox localization yaml](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/ros2/config/mapper_params_localization.yaml)).

## 필터 계열은 F1TENTH의 표준이지만 지도를 기억하지 못한다

### 추정기, 입력, 관측 모델

MCL은 샘플로 belief를 표현하고, motion model로 전파하고, 센서 likelihood로 가중한 뒤 재샘플링한다 ([Dellaert et al. 1999](https://www.ri.cmu.edu/pub_files/pub1/dellaert_frank_1999_2/dellaert_frank_1999_2.pdf)). KLD-sampling은 점유된 상태공간 bin 수로 particle 수를 정해 KL 오차를 ε 이하로 묶는다. 그래서 전역 위치추정 때는 particle을 많이, 추적 때는 적게 쓴다 ([Fox 2003](https://doi.org/10.1177/0278364903022012001)). nav2 AMCL은 KLD(500–2000, ε 0.05)와 Augmented MCL random injection을 갖고 있다. 다만 injection은 기본값(`recovery_alpha_fast/slow` = 0)으로 꺼져 있고, motion model은 Differential과 Omni만 제공하며 Ackermann 모델은 없다. 오도메트리 토픽을 구독하지 않고, 스캔 타임스탬프 시점의 base→odom TF 변위를 쓴다 ([nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)). 즉 AMCL의 motion input은 **속도가 아니라 변위 증분**이다. 기본 관측 모델은 likelihood field(60 beams, σ_hit 0.2)로, 거리 변환을 미리 계산해 두므로 ray casting이 없다. 대신 occlusion을 모르고 "short" 항이 없다.

MIT racecar particle_filter는 F1TENTH의 사실상 기준선이다. 4000 particle 고정, 매 업데이트 multinomial 재샘플링, 18번째 beam마다 하나씩 쓰는 4성분 beam model, likelihood에 1/2.2 거듭제곱 tempering을 쓴다. 오도메트리 pose delta에 고정 σ(0.05, 0.025, 0.25) 가우시안 노이즈를 더해 전파한다. 공분산은 발행하지 않고, heading을 원형 평균이 아닌 선형 평균으로 계산하며, 스캔과 오도메트리의 시간 정렬도 없다 ([particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py), [localize.launch](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/launch/localize.launch)). 이 필터의 핵심은 rangelibc의 CDDT ray casting이다. Jetson TX1 단일 스레드에서 40 Hz로 CDDT 2400 particle, LUT 8500 particle을 처리하고, CDDT와 LUT는 위치와 무관하게 거의 상수 시간이라 최악 실행시간 예산을 잡기 좋다. CDDT는 또 장애물 추가·삭제 시 전체를 다시 계산하지 않아도 되는 유일한 가속 구조다 ([Walsh & Karaman](https://arxiv.org/pdf/1705.01167)). 세션마다 지도가 바뀌는 환경이라면 이 성질이 중요하다.

ForzaETH의 SynPF는 레이싱에 맞춘 개량판이다. diff-drive 모델이 고속에서 "비현실적으로 큰 각 불확실성"을 만든다는 이유로 TUM motion model을 채택했고, 트랙 앞쪽에 beam을 더 배치하는 "boxed" beam layout을 쓴다 ([Lim et al. 2024](https://arxiv.org/html/2401.07658v3)). 입력은 VESC ERPM과 **명령** 조향각으로 만든 휠 오도메트리이며, 이를 robot_localization EKF가 50 Hz로 IMU 각속도·heading과 융합한 뒤 PF에 넘긴다. 이 EKF는 IMU 가속도를 노이즈 때문에 쓰지 않고, 횡속도를 0으로 가정하므로 sideslip을 모델링하지 않는다 ([Baumann et al. 2024](https://arxiv.org/html/2403.11784)). 결국 어떤 레이싱 PF도 IMU를 직접 쓰지 않고, 슬립을 모델링하지 않으며, 조향과 휠속도를 직접 제어 입력으로 쓰는 것은 SynPF의 실험적 "arc" 모델뿐이다 ([ForzaETH/particle_filter](https://github.com/ForzaETH/particle_filter)).

### 정확도, 속도 의존성, 공분산

F1TENTH PF의 보고 정확도는 대략 4–14 cm, 0.4–1.5° 범위이고 속도가 오르면 나빠진다. Local_INN 논문의 GPU PF 기준선은 시뮬레이션 트랙에서 1 m/s 때 0.045 m/0.40°였고 5 m/s에서 0.139 m/1.46°로 커졌다 ([Zang et al. 2022](https://arxiv.org/pdf/2209.11925)). 다만 이 PF는 Jetson NX에서 45 Hz로 제한된 특정 설정이라, 잘 튜닝된 PF가 같은 비율로 나빠진다는 증거로 보기는 어렵다. 이 속도 의존성에는 deskew 부재와 시간 비정렬이 상당 부분 기여한다는 것이 이 보고서의 추론이다. 공분산 품질은 체계적으로 검증된 적이 없다. nav2는 최고 가중치 클러스터의 평균을 포즈로 발행하면서 공분산은 전체 particle 집합에서 계산한다 ([nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)). 그 결과 2차 클러스터가 있으면 공분산이 부풀어 모호성 신호로는 쓸 수 있지만, 평균의 실제 오차와는 맞지 않는다. F1TENTH PF 공분산의 NEES 연구는 찾지 못했다.

### 전역 위치추정, 지도 변화, 직선 퇴화

PF는 다중 가설을 갖고 있지만 레이싱 구현에서 자동 복구는 사실상 없다. CDDT 논문의 실험조차 필터가 발산하면 모션캡처 정답으로 수동 리셋했다 ([Walsh & Karaman](https://arxiv.org/pdf/1705.01167)). 지도 불일치는 beam model의 z_short와 z_rand, beam 다운샘플링, AMCL의 선택적 beam skipping으로 암묵적으로만 흡수한다. ForzaETH는 아예 대회마다 free practice 때 Cartographer로 지도를 새로 만든다 ([Baumann et al. 2024](https://arxiv.org/html/2403.11784)). 직선 구간에서는 beam likelihood가 진행 방향으로 평평해지므로 particle이 motion noise만큼 퍼지고, 특징이 돌아오면 다시 수렴한다. 이것은 오히려 올바른 퇴화 처리에 가깝다. 다만 매 스텝 재샘플링과 tempering이 겹쳐 올바른 종방향 위치의 particle이 너무 적게 남으면, 자기유사 트랙에서 코너 출구가 엉뚱한 코너에 맞춰질 위험이 있다. SynPF가 레이싱에서 보여준 진짜 장점은 정점 정확도가 아니라 **나쁜 오도메트리에서의 우아한 성능 저하**다. 모션캡처 4×4 m 시험에서는 Cartographer(0.0535 m RMSE)보다 오히려 크게 부정확했다(0.1998 m). 그러나 휠 스핀 상황에서 Cartographer가 차를 트랙 중앙에 있다고 추정하는 동안 실제 차는 배리어에 부딪혀 있었고, SynPF는 같은 데이터에서 scan alignment 97–100%를 유지했다 ([Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)).

### EKF/UKF 융합 계층

EKF/UKF는 대개 독립 로컬라이저가 아니라 계층으로 쓰인다. 전형적인 F1TENTH 구조에서는 EKF가 오도메트리와 IMU를 융합해 매끄러운 odom 프레임을 만들고, PF나 Cartographer가 map→odom을 보정한다. 지도 기반 포즈를 명시적 관측으로 융합한 예는 둘이다. TUM은 Roborace DevBot에서 AMCL 기반 LIDAR 포즈와 GPS를 Kalman filter로 병렬 융합했다 ([Stahl et al. 2019](https://www.e3s-conferences.org/10.1051/e3sconf/20199504002)). Local_INN은 네트워크 포즈와 공분산을 kinematic bicycle EKF의 관측으로 넣었다 ([Zang et al. 2022](https://arxiv.org/pdf/2209.11925)). F1TENTH 전용 UKF 로컬라이저는 찾지 못했다. 이 계층의 품질은 상류 로컬라이저가 정직한 공분산을 주는지에 전적으로 달려 있다.

## 스캔 매칭은 싸고 정확하지만 전역 복구와 정직한 공분산이 없다

스캔-지도 정합 계열은 모두 예측으로 시드를 받는 단일 가설 국소 최적화기다. CSM만 예외적으로 prior 주변 탐색창을 전수 탐색한다. 비용 함수는 네 갈래다. CSM은 래스터화된 likelihood 격자의 상관 점수를, Hector와 LaMa는 occupancy 또는 거리장의 보간값에 Gauss-Newton을, NDT는 셀별 가우시안 likelihood를, ICP 계열은 point-to-point 또는 point-to-line 거리를 쓴다. Olson의 CSM은 고해상도(3 cm)와 저해상도(30 cm) LUT를 두고 저해상도 셀에 자식들의 최댓값을 저장한다. 그래서 상한 기반 가지치기로 참 피크를 잃지 않는다 ([Olson 2009 요약](https://blog.youkuaiyun.com/weixin_30348519/article/details/97521474), 2차 출처). 후속작 M3RSM은 큰 위치 불확실성에서도 "local-minimum-proof" 전수 정합을 실용화했다고 밝힌다 ([Olson 2015](https://april.eecs.umich.edu/pdfs/olson2015scanmatch.pdf)). Hector는 bilinear 보간된 occupancy에 대해 다해상도 피라미드에서 Gauss-Newton을 돌리고, 오도메트리 없이도 동작하도록 설계됐다 ([hector_mapping wiki](https://wiki.ros.org/hector_mapping)). LaMa(iris_lama)는 Lau·Sprunk·Burgard의 동적 거리맵 위의 연속 likelihood field로 정합한다. 이 거리맵은 증분 갱신을 지원하므로 지도를 다시 만들지 않고 고칠 수 있다. 라이선스는 BSD-3이고, 최소 사양으로 Raspberry Pi 3B+를 제시한다 ([iris_lama](https://github.com/iris-ua/iris_lama)).

현대적 설계 철학에서는 KISS-ICP가 가장 시사적이다. 등속 모델 하나로 초기값과 deskew를 동시에 처리하고, 해시 voxel 로컬 맵에 point-to-point ICP를 적용한다. 보정 포즈가 예측에서 벗어난 정도로 σ를 온라인 추정해 correspondence 게이트를 τ=3σ로, Geman-McClure 커널 스케일을 σ/3로 **스스로 조정**한다 ([Vizzo et al. 2023](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)). KITTI-raw에서 등속 deskew만으로 상대 이동 오차가 0.91%에서 0.49%로 거의 절반이 됐고, 이는 IMU deskew(0.51%)와 같은 수준이었다. 3D 64-beam 데이터에서 38 Hz로 동작하므로, 약 100배 적은 점을 다루는 2D에서 40 Hz는 여유롭다는 추론이 가능하다. Kinematic-ICP는 ICP 최적화 안에 평면 이동체의 기구학 제약을 넣고 휠 오도메트리와 라이다의 비중을 동적으로 조정한다. 저자들은 이것이 복도 같은 특징 빈약 환경에서 도움이 된다고 말한다 ([Guadagnino et al. 2025](https://arxiv.org/abs/2410.10277)). 이를 F1TENTH용으로 포크한 kinematic_localization은 frozen voxel map에 정합하고, 스캔 끝을 감싸는 오도메트리로 deskew한 뒤, 드리프트하는 레이싱카를 위한 soft lateral DOF를 추가했다. 다만 커밋 4개 수준의 초기 단계이고, 전역 위치추정은 없다 ([kinematic_localization](https://github.com/PARKasd/kinematic_localization)). NDT-MCL은 NDT 표현을 쓰는 particle filter인데, 반정적 객체가 있는 동적 환경에서 정확도가 떨어져 dual-timescale 변형(DT-NDT-MCL)이 나왔다 ([IRI UPC](https://www.iri.upc.edu/publications/show/1499)).

이 계열의 공통 약점은 세 가지다. 첫째, **전역 위치추정이 없다**. 모두 근사 초기 포즈가 필요하고, 넓은 창의 CSM/M3RSM만이 범위가 제한된 relocalizer에 가깝다. 둘째, **공분산이 부정확하거나 아예 없다**. Censi의 closed-form ICP 공분산은 낙관적이라고 알려져 있다 ([CELLO-3D](https://arxiv.org/pdf/1810.01470)). KISS-ICP와 kinematic_localization은 공분산을 내지 않는다. CSM의 상관 응답면 공분산만이 다봉성을 반영한다. 셋째, **명시적 퇴화 검출이 없다**. 표준 도구는 Zhang·Kaess·Singh의 Hessian 고유값 기반 degeneracy factor와 solution remapping으로, 잘 조건화된 방향만 갱신한다 ([Zhang et al. 2016](https://frc.ri.cmu.edu/~zhangji/publications/ICRA_2016.pdf)). 하지만 iris_lama, hector, csm, KISS-ICP 어느 것도 이를 구현했다는 근거는 찾지 못했다. 레이싱 증거는 이 계열이 오도메트리 prior에 기대면 슬립에 무너진다는 점을 보여준다. 스캔 매칭 front end를 가진 Cartographer가 정확히 그렇게 실패했다 ([Lim et al. 2024](https://arxiv.org/pdf/2401.07658)). 레이싱 속도에서 non-PF 스캔-지도 로컬라이저를 직접 벤치마크한 자료는 없다.

## 그래프 계열은 로컬 맵으로 변화를 흡수하는 대신 오도메트리 prior와 잘못된 constraint에 취약하다

### Cartographer pure localization의 실제 구조

Cartographer의 local SLAM은 각 스캔을 최근 서브맵에 Ceres로 정합한다. 비용은 Σ(1 − M_smooth(T_ξ h_k))²이고, M_smooth는 bicubic 보간된 확률 격자다. 이 방식은 sub-cell 정밀도를 주지만 좋은 초기값이 필요하다. 백엔드는 SPA로 모든 서브맵과 스캔 포즈를 최적화한다 ([Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)). Pure localization에서는 사전 지도가 FROZEN trajectory가 된다. 새 노드가 frozen 서브맵과 constraint를 맺는 경로는 두 가지다. 하나는 연결된 지 `global_constraint_search_after_n_seconds`(10 s) 이내라면 초기 상대 포즈를 가진 local search이고, 다른 하나는 `global_sampling_ratio`(0.003)로 샘플링된 초기값 없는 global BBS 탐색이다. 살아 있는 trajectory 쪽은 trimmer가 최근 서브맵 3개만 유지한다 ([pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc), [map_builder.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/map_builder.cc)). 기본값 `optimize_every_n_nodes` 90에 0.2 m motion filter를 곱하면, 직선에서는 보정이 약 18 m마다 한 번밖에 일어나지 않는다. 공식 문서가 pure localization에서 이 값을 "강하게 줄이라"고 권하는 이유가 여기에 있다 ([Cartographer tuning](https://google-cartographer-ros.readthedocs.io/en/latest/tuning.html)).

오도메트리와 IMU는 두 경로로 들어온다. 하나는 scan-match prior를 만드는 pose extrapolator이고(기본은 등속 extrapolator), 다른 하나는 전역 SPA의 오도메트리 잔차(가중치 1e5)다 ([trajectory_builder_2d.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/trajectory_builder_2d.lua), [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)). ForzaETH는 전역 오도메트리 가중치를 0으로 두고 Ceres scan matcher의 translation/rotation weight를 5/8로 낮췄다. 그래도 EKF를 거친 오도메트리가 extrapolator prior로 들어가고, scan matcher의 가중치가 그 prior 쪽으로 당긴다. 슬립 실패는 이 경로를 통해 일어난다. 직선에서는 scan-to-submap이 진행 방향으로 약하게 구속되므로, 최적화가 그 방향을 prior에 맡긴다. 그런데 휠 슬립이 가장 큰 방향이 바로 그 진행 방향이다. Cartographer의 constraint는 정합별 공분산이 아니라 고정 스칼라 가중치를 쓰므로(예: `loop_closure_translation_weight` 1.1e4), 특징이 풍부한 코너와 복도 같은 직선이 **같은 information matrix**를 받는다 ([pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)). Hess 논문은 Olson 방식이나 Ceres로 공분산을 구할 수 있다고 썼지만 배포판은 그렇게 하지 않는다.

레이싱 성능은 "그립이 좋을 때는 최고"로 요약된다. i5-10210U NUC에서 200 Hz 출력(SynPF 50 Hz), 상태추정 지연 5.03 ms, 모션캡처 RMSE 5.35 cm를 기록했다. 대신 스택 전체 CPU는 268%로, PF의 169%보다 많이 썼다 ([Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)). 200 Hz 출력은 스캔 매칭 사이를 오도메트리로 외삽한 포즈이므로, 그 매끄러움 자체가 오도메트리 품질에 달려 있다. 전역 BBS는 정밀하지만 자기대칭 환경에 약하다. 루프 클로저 정밀도는 대부분 데이터셋에서 93–99.8%였지만 Freiburg hospital에서는 77.3%로 떨어졌고, 저자들은 사무실 칸막이 같은 "locally symmetric" 환경의 오검출을 Huber loss로 완화한다고 설명한다 ([Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)). 저장소는 Apache-2.0이지만 README에 "더 이상 활발히 유지보수되지 않는다"고 명시돼 있다 ([cartographer GitHub](https://github.com/cartographer-project/cartographer)).

### slam_toolbox와 sliding-window factor graph

slam_toolbox localization은 Karto 기반이다. 직렬화된 pose graph를 불러온 뒤 현재 세션 스캔을 노드로 추가해 옛 그래프와 constraint로 묶고, rolling buffer에서 만료시켜 제거한다. 저자는 이를 "elastic pose-graph"라고 부른다. 이 buffer는 환경 변화를 받아들여 위치추정을 개선하지만, 변화를 영구 저장하지는 못한다 ([Macenski & Jambrecic 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)). Karto의 correlative matcher는 응답면에서 공분산을 계산하고 `loop_match_maximum_variance_coarse`로 게이팅한다. 이 점이 고정 가중치를 쓰는 Cartographer와 다르다. 반면 IMU 입력이 없고, 0.5 m 이동마다 갱신하며, 저자 스스로 elastic localization이 "상당한 튜닝과 고품질 오도메트리"를 요구한다고 경고한다 ([slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox)). LGPL-2.1이라 permissive 라이선스의 Rust 재구현에는 부담이 된다. 레이싱 속도의 localization 모드 결과는 찾지 못했다. F1TENTH에서는 주로 지도 작성에 쓰인다 ([Evans et al. 2024](https://arxiv.org/html/2402.18558v1)).

새 설계에 가장 직접적인 본보기는 Merfels·Stachniss의 sliding-window chain pose graph다. N개의 오도메트리 소스를 between factor로, M개의 전역 포즈 소스(예: 라이다-지도 매처)를 unary factor로 넣고, 오래된 노드는 버리지 않고 prior 노드로 marginalize한다. 그냥 버리면 conditioning이 되어 과신(overconfidence)이 생기기 때문이다. 체인 구조라 fill-in이 없다. Audi A6로 16 km를 달린 실험에서 25 ms 간격 1000노드(25 s 창)를 노트북 코어 하나로 약 20 Hz, 지연 10 ms 이하로 처리했다. 위치 RMS 오차는 0.38 m로, 입력 소스들의 RMS 오차(1.06/1.23/0.28 m, 비백색·편향)보다 작았다 ([Merfels & Stachniss 2016](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/merfels16iros.pdf)). 창 길이를 바꾸면 같은 프레임워크가 필터에서 배치 최적화까지 연속적으로 바뀐다는 점도 중요하다. 2D 라이다, 오도메트리, IMU를 사전 occupancy 지도에 맞추는 factor graph 로컬라이저 중 유지보수되고 벤치마크가 있는 오픈소스는 찾지 못했다.

## 학습 계열은 관측 모델만 바꿀 때 가장 강하고, 지도 변화에는 아직 답이 없다

학습 계열은 세 갈래로 나뉜다. 첫째, 네트워크를 필터 안에 넣는 방식(IR-MCL, LocNDF, ENM-MCL)이다. 고전 MCL과 오도메트리 motion model을 그대로 두고 지도와 관측 모델만 신경망으로 바꾼다. 둘째, 네트워크와 경량 필터를 결합하는 방식(Local_INN+EKF)이다. 셋째, 순수 네트워크(포즈 회귀, 학습 오도메트리)다. 정확도 증거는 첫째 갈래가 가장 강하다. ENM-MCL은 YouBot과 UTM-30LX 실내 데이터에서 1.96–5.82 cm, 0.41–0.97°를 기록했다. AMCL은 같은 데이터에서 seq 3–5를 실패했다. 전역 위치추정 성공률은 ENM-MCL이 모든 시퀀스 100%, AMCL은 40/100/0/0/0%였다. GPU(Quadro RTX 5000)에서 추적은 1k particle로 250 Hz였고, 초기화는 80k particle로 4 Hz였다 ([Kuang et al. 2025](https://arxiv.org/html/2503.23480)). IR-MCL(27 Hz 추적)과 LocNDF(2.8 Hz)는 40 Hz 추적에 미치지 못한다 ([IR-MCL](https://ar5iv.labs.arxiv.org/html/2210.03113)). ENM-MCL만 MIT 라이선스로 공개돼 있다 ([enm-mcl](https://github.com/PRBonn/enm-mcl)).

Local_INN은 F1TENTH에 가장 가까운 학습 방법이다. normalizing-flow INN의 정방향은 포즈→스캔(암묵적 지도)이고, 역방향은 스캔+잠재변수→포즈다. 이전 포즈를 반올림한 "zone"을 조건으로 넣어 대칭성을 처리하므로 사실상 추적기다. 학습 데이터는 slam_toolbox 지도에서 ray casting한 100k 쌍이고, 지도마다 네트워크를 따로 학습한다. Jetson Xavier NX에서 TensorRT로 270 Hz였고, 5 m/s 시뮬레이션 트랙에서 Local_INN+EKF는 0.034 m/0.133°로 같은 조건 PF의 0.139 m/1.46°보다 좋았다. 그러나 1 m/s 실제 복도에서는 PF가 더 정확했고(0.039 m 대 0.093 m), 정답 자체가 오프라인 PF였다. 대칭 복도에서의 전역 수렴률은 10스캔 후 66.4%에 그쳤다 ([Zang et al. 2022](https://arxiv.org/pdf/2209.11925)). 공개 코드는 찾지 못했다. 미분가능 particle filter(DPF, PF-net)는 motion과 관측 모델을 end-to-end로 학습하지만, 2023년 서베이는 "LiDAR 기반 DPF는 현재 없다"고 결론지었다 ([Global LiDAR localization survey 2023](https://arxiv.org/pdf/2302.07433), [Jonschkowski et al. 2018](https://arxiv.org/abs/1805.11122v2)). 2D 스캔 학습 오도메트리는 고전 스캔 매칭보다 부정확하다는 평가를 받는다. 특징이 빈약한 고속도로 시퀀스는 아예 예측이 불가능해 평가에서 뺐을 정도다 ([Valente et al. 2019](https://arxiv.org/pdf/1902.08536)). 학습 포즈 회귀는 미터 수준이다 ([MoLi-PoseNet 관련 Zhao et al. 2020](https://isprs-archives.copernicus.org/articles/XLIII-B1-2020/541/2020/)). 단일 평면 2D 스캔용 학습 place recognition 기술자는 검증된 벤치마크를 찾지 못했다.

레이싱 관점에서 학습 계열의 결정적 결함은 **지도가 바뀌면 재학습해야 하는데, 그 비용과 변화 강건성을 평가한 연구가 하나도 없다**는 점이다. IMU 융합이나 deskew를 다룬 연구도, 직선 퇴화 방향의 비등방 공분산을 다룬 연구도 없다. 현재로서는 새 시스템의 핵심 추정기가 아니라 관측 모델 모듈이나 relocalizer 후보로 보는 것이 맞다.

## Lifelong 연구는 갱신 전략이 추정기 계열보다 중요하다는 것을 보여준다

변화하는 환경을 명시적으로 모델링하는 방법은 두 갈래다. 하나는 셀별 동적 모델이다. Tipaldi 등은 RBPF와 셀별 HMM을 결합했지만, particle마다 HMM 지도를 들고 있어 메모리가 핵심 문제로 남았고 공개 구현도 없다. 이들은 또 영구 SLAM이 변화 환경에서 "매우 비일관적인" 지도를 만든다는 것을 보였다 ([Tipaldi et al. 2013](https://api.crossref.org/works/10.1177%2F0278364913502830), 요약 [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)). Biber·Duckett은 5개 시간 스케일 샘플 지도를 5주간 실험했고 ([Biber & Duckett 2009](https://repository.lincoln.ac.uk/articles/journal_contribution/Experimental_analysis_of_sample-based_maps_for_long-term_SLAM/24345547)), FreMEn은 셀 상태를 주파수 성분으로 모델링한다 ([FreMEn](https://www.github.com/gestom/fremen)). 다른 하나는 정적 지도와 단기 지도를 함께 쓰는 방식이다. DT-NDT-MCL은 정적 지도와 단기 NDT 지도 중 국소적으로 나은 쪽을 골라, 동적 장면 3개 데이터셋 모두에서 NDT-MCL과 일반 SLAM을 앞섰다 ([Valencia et al. 2014](https://www.iri.upc.edu/publications/show/1499)).

가장 실용적인 증거는 실제 데이터의 두 연구다. Sun 등은 생산 공장과 물류센터에서 PF, distance filter, Olson 스캔 매칭을 결합하고, 포즈 확신도가 60%를 넘을 때만 단일 전역 지도를 갱신했다. 물류센터(137×99 m)에서 AMCL은 평균 10.1 m 오차로 0/10 성공에 그쳤고, distance filter만 추가해도 0/10이었다. 반면 이 방법(DL)은 0.110 m로 10/10을 성공했다. 실패 원인은 particle deprivation에 의한 발산이었다 ([Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)). Dominguez 등은 붐비는 주차장에서 23일간 12.42 km를 RTK 정답으로 비교했다. 지도를 갱신하지 않으면 주차장이 가득 찼을 때 크게 실패했고, 매번 전부 갱신하면 잃지는 않았지만 지도가 흐려져 횡 σ가 5 cm에서 12 cm로 늘었다. **고정 구조물을 동결하고 나머지만 갱신하는** 방식은 23일 동안 σ 5–6 cm를 유지했다 ([Dominguez et al. 2020](https://arxiv.org/pdf/2003.07726)). 그래프 쪽의 lifelong은 아직 미성숙하다. slam_toolbox의 노드 제거 lifelong 모드는 저자 스스로 "highly experimental"이라 부르고, 외부 평가에서도 "poor performance"를 보였다 ([slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox), [Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443)). 레이싱 트랙에서 세션 사이에 바뀌는 것은 주로 배리어 배치, 추가·제거된 물체, 트랙 주변의 사람과 차다. 고정 벽은 그대로이므로, 이 상황은 Dominguez의 "고정 구조 동결 + 나머지 갱신"과 Sun의 확신도 게이팅이 잘 작동한 조건에 가깝다.

## 비교표

아래 두 표는 노트의 근거를 압축한 것이다. "미확인"은 이번 조사에서 1차 출처로 확인하지 못한 항목이다. 정확도는 서로 다른 데이터·정답·속도에서 나온 값이라 직접 비교할 수 없다.

**표 1. 구조와 강건성**

| 방법 | 추정기 | Motion input | 관측 모델 / 지도 | 전역 재위치·kidnap | 지도 변화·동적 객체 |
|---|---|---|---|---|---|
| MCL / AMCL (nav2) | SIR PF, KLD 500–2000 | odom TF 변위 증분, Diff/Omni α1–α5 | likelihood field(기본) 또는 beam / occupancy grid | 균일 재초기화 서비스, Augmented MCL(기본 off) | z_rand·beam skip로 암묵 흡수, 갱신 없음 |
| MIT PF + rangelibc | SIR PF, 4000 고정, 매번 재샘플 | odom pose delta + 고정 σ | 4성분 beam model, CDDT/LUT ray cast | 시작·클릭 시 균일 초기화, 자동 복구 없음 | z_short가 앞 차량 흡수, CDDT 증분 편집 가능 |
| SynPF (ForzaETH) | SIR PF, 2000–3000 고정 | EKF(ERPM+명령 조향+자이로) 오도메트리, TUM 모델 | beam model + boxed layout, LUT/PCDDT | 문서화된 자동 복구 없음 | 대회마다 지도 재작성 |
| EKF/UKF 융합 | EKF(robot_localization), Local_INN EKF | 휠 twist + 자이로 (가속도 미사용) | 상류 로컬라이저 포즈 | 상류에 의존 | 상류에 의존 |
| CSM (Olson) | 창 전수 탐색, 다해상도 | prior 창 | 래스터 likelihood 상관 | 창 크기 내 bounded 탐색 | 고정 게이트 |
| Hector | Gauss-Newton | 이전 포즈(오도메트리 선택) | occupancy 보간, 피라미드 | 없음 | 정량 평가 없음 |
| NDT-MCL / DT-NDT-MCL | PF | 오도메트리 | NDT 셀 가우시안 / 정적+단기 NDT | PF 기반 | DT 변형이 동적 장면에서 우위 |
| ICP / PL-ICP / libpointmatcher | 국소 최적화 | 초기값 | point-to-point/line | 없음 | 필터 체인(미확인) |
| KISS-ICP | 국소 최적화 | 등속 모델 | 해시 voxel 로컬 맵, Geman-McClure | 없음(오도메트리 전용) | 자가조정 τ=3σ 게이트 |
| Kinematic-ICP / kinematic_localization | 국소 최적화 + 기구학 제약 | 휠 오도메트리 증분(prior·deskew) | frozen voxel map | 없음 | 게이팅·진단만 |
| LaMa (iris_lama) | GN/LM | 초기값(세부 미확인) | 동적 거리맵 likelihood field | 없음 | 거리맵 증분 갱신 가능 |
| Cartographer pure loc. | 로컬 Ceres + SPA, frozen trajectory | extrapolator(등속 기본, odom/IMU 선택) + SPA odom 잔차 | bicubic 확률 서브맵, BBS constraint | 샘플링된 전역 BBS(0.003, score 0.6) | 최근 서브맵 3개가 흡수, 심한 변화에 오매칭 |
| slam_toolbox loc. | Karto 그래프 + Ceres | odom TF, IMU 없음 | correlative matcher, 원시 스캔+그래프 | 초기 포즈 필요, 전역 서비스 없음 | rolling buffer가 흡수, 영구 저장 불가 |
| Sliding-window FG (Merfels) | 고정 지연 체인 그래프 + marginalization | N개 오도메트리 between factor | M개 전역 포즈 unary factor | 상류 소스에 의존 | 소스 설계에 의존 |
| Local_INN | INN + 선택적 EKF | EKF에 bicycle+odom | 지도별 INN 가중치 | zone 다중 가설, 대칭 복도 66% | 재학습 필요, 미평가 |
| IR-MCL / LocNDF / ENM-MCL | 고전 MCL | odometry motion model | 신경 occupancy/거리장 | PF 전역, ENM-MCL 100% | 재학습 필요, 미평가 |
| DPF / PF-net | 미분가능 PF | 학습 motion model | 학습 관측 | PF | 2D 라이다 사례 없음 |
| 학습 오도메트리 / place recognition | CNN/LSTM, 기술자 DB | 스캔만 | 학습 특징 | 루프 검출(98.2%) | 미평가 |
| Lifelong (Tipaldi, Sun DL, FreMEn, Dominguez) | RBPF+HMM, PF+SM+지도갱신 | 오도메트리 | 셀별 동적 모델, 확신도 게이트 갱신, 고정 구조 동결 | PF 기반 | 명시적 처리, 실데이터 10/10 |

**표 2. 성능과 성숙도**

| 방법 | 계산 비용·rate | 보고 정확도(데이터) | 공분산 | 직선 퇴화 | 고속·deskew | 오픈소스·라이선스·성숙도 |
|---|---|---|---|---|---|---|
| MCL / AMCL (nav2) | 단일 스레드 C++ | F1TENTH 공식 수치 없음, Vega-Torres sim 8.5 cm | 전체 집합 공분산(부풀려짐) | 없음, particle 확산 | TF 시간정렬, deskew 없음, Ackermann 없음 | nav2, 유지보수 활발, 성숙 |
| MIT PF + rangelibc | TX1 40 Hz 2400–8500 p | sim 4.5→13.9 cm (1→5 m/s) | 없음 | 없음 | 시간정렬·deskew 없음 | 라이선스 미표기, ROS 1 |
| SynPF | 1.25 ms, 50 Hz, CPU 169% | 횡 8.2/7.7 cm (실차 7.6 m/s), mocap 20 cm | 미문서화 | boxed layout | deskew 없음(미확인), TUM 모델 | MIT, 레이싱 실전 |
| EKF/UKF 융합 | 무시 가능 | Local_INN+EKF 3.4 cm (sim 5 m/s) | 상류 품질 의존 | 상류 의존 | 지연 보상 필요 | robot_localization 성숙 |
| CSM | CPU 실시간, GPU 변형 | 미수집 | 상관 응답면(다봉 인지) | 국소 최소 회피, 모호성은 남음 | 즉시 스캔 가정 | csm(미확인 LGPL) |
| Hector | 저렴 | 미수집 | 미확인 | 없음 | 즉시 스캔 가정 | ROS 1, BSD(미확인) |
| NDT-MCL / DT | 실시간 | 2.4 cm 미만(산업, 2차 출처) | PF 확산 | 없음 | 미확인 | 연구 코드 |
| ICP / PL-ICP | 저렴 | 미수집 | Censi(낙관적) | 없음 | 없음 | 다수, 성숙 |
| KISS-ICP | 3D 38 Hz | KITTI 0.49% | 없음(σ_t만) | 없음 | 등속 deskew로 오차 절반 | MIT, 성숙 |
| Kinematic-ICP / fork | 미측정 | 수치 없음 | 미문서화 | 오도메트리 재가중 | 오도메트리 deskew | MIT, 4 commits |
| LaMa | RPi 3B+ 가능 | 미수집 | 미확인 | 없음 | 즉시 스캔 가정 | BSD-3, ROS 2 미확인 |
| Cartographer pure loc. | 200 Hz 출력, CPU 268% | mocap 5.35 cm, 횡 6.9→11.4 cm(슬립) | 고정 가중치, 미발행 | 없음, odom prior에 의존 | num_accumulated_range_data 언워핑 | Apache-2.0, 유지보수 중단 |
| slam_toolbox loc. | 실시간, 0.5 m 게이트 | sim 3.7–38 cm | 응답면 공분산 + scale | 없음 | 미확인 | LGPL-2.1, 유지보수 활발 |
| Sliding-window FG | 20 Hz, 1000 노드 1코어 | Audi 16 km 0.38 m | marginal 공분산(일관성 설계) | factor 설계에 의존 | 설계에 의존 | 2D 지도 로컬라이저 공개 구현 없음 |
| Local_INN | Jetson NX 270 Hz | sim 5 m/s 3.4 cm, 실차 복도 9.3 cm | z 샘플링 공분산, 미보정 | 미처리 | 속도에 둔감, deskew 없음 | arXiv만, 코드 없음 |
| IR-MCL / LocNDF / ENM-MCL | GPU 2.8–250 Hz | 실내 2–12 cm | particle 확산 | 미처리 | 미처리 | ENM-MCL MIT, 연구 단계 |
| DPF / PF-net | GPU | 비전 sim | particle | — | — | 연구 코드 |
| 학습 오도메트리 / PR | CPU 15 ms | 절대 0.02 m/frame, 고전보다 열세 | 없음 | 특징 빈약 시 실패 | 없음 | 연구 단계 |
| Lifelong | 실시간(PF 500) | Sun 0.11 m 10/10, Dominguez σ 5–6 cm | PF 확산 | — | — | 대부분 비공개, FreMEn 공개 |

## 가설 평가: 이기는 쪽은 그래프가 아니라 단기 기억이다

사용자 가설은 "정적 지도 필터는 지도가 바뀌면 깨지기 쉽고, 로컬 매핑 front end를 가진 그래프 SLAM이 더 견고하다"이다. 이 가설에는 강한 지지 증거가 있다. 시뮬레이션에서 중간 수준 불일치가 생기자 AMCL은 33.7 cm, GMCL은 24.3 cm로 나빠졌지만 Cartographer는 7.2 cm를 유지했다. 저자들은 PF가 최신 관측 하나만 쓰는 반면 그래프 방식은 최근 관측 이력을 활용한다고 설명한다 ([Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443)). 실제 데이터에서도 정적 지도 AMCL은 Sun 등의 물류센터에서 0/10으로 무너졌다 ([Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)).

그러나 같은 증거들이 가설의 인과 구조를 바로잡는다. 첫째, Sun 등의 DL은 **필터**다. distance filter, 스캔 매칭, 확신도 게이팅 지도 갱신을 붙인 PF가 10/10을 달성했다. 이득을 만든 것은 추정기 계열이 아니라 지도 갱신, 곧 단기 기억이었다. 둘째, 그래프 방식에는 고유한 실패 양식이 둘 있다. 하나는 심한 불일치에서 Cartographer가 "항상 잘못된 data association을 찾아" 실패한 것이다. 이때는 단일 스캔으로 판단하는 PF가 모호성에 더 강했다 ([Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443)). 다른 하나는 오도메트리 prior 의존성으로, 레이싱 실차에서 Cartographer는 슬립에 67% 나빠지고 휠 스핀에서는 파국적으로 실패했다 ([Lim et al. 2024](https://arxiv.org/html/2401.07658v3), [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)). 셋째, 프로젝트 자체 예비 결과(대부분 시뮬레이션, 문헌 아님)는 세 번째 실패 양식을 보탠다. 실차 f.pbstream 지도와 시뮬레이션 지도 모두에서 같은 트랙 구간들이 진행 방향으로 자기유사했다. 그 결과 코너 다음 직선에서 1.4–1.9 m 앞의 잘못된 frozen-map constraint가 받아들여져 추적 재시작 후 1.3 m 포즈 점프가 났다. 고정 가중치 constraint와 score 임계값만으로는 "그럴듯하지만 진행 방향으로 틀린" 정합을 걸러내지 못한다는 뜻이다.

이를 정리하면 더 정확한 가설은 이렇다. **"단일 스캔을 정적 지도에 맞추는 로컬라이저는 지도에 없는 구조를 맞는 beam이 일정 비율을 넘으면 무너진다. 이는 단기 기억(로컬 서브맵, 단기 지도, 확신도 게이팅 갱신)으로 대부분 고쳐진다. 그래프 로컬라이저는 이 기억을 공짜로 얻지만, 오도메트리 prior 의존성과 자기유사 구간의 잘못된 전역 constraint라는 대가를 치른다."** 레이싱카에는 두 번째 절이 특히 무겁다. 8 m/s에서 슬립은 매 랩 생기는 일이지만 지도 변화는 세션마다 한 번 생긴다. 지도 변화와 고속 슬립을 같은 플랫폼에서 동시에 시험한 연구는 없다. 그러므로 "그래프가 더 견고하다"는 결론은 아직 레이싱 조건에서 검증되지 않았다.

## 고속 레이싱 + 변화 지도 로컬라이제이션의 연구 공백

**교차 스트레스 평가가 없다.** 지도 변화(배리어 이동, 물체 추가)와 슬립을 동시에 가한 비교가 문헌에 없다. 실제 환경에서 AMCL, Cartographer, slam_toolbox를 통제된 지도 변화와 정답으로 직접 비교한 연구도 없다. 세션 간 레이아웃이 바뀐 소형 레이싱 트랙 공개 데이터셋도 없다 ([Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443), [Lim et al. 2024](https://arxiv.org/html/2401.07658v3)). ForzaETH의 모션캡처 검증은 4×4 m에 그쳐 접지 한계의 슬립을 일으키지 못하고, 대회에서는 랩타임을 대리 지표로 쓴다 ([Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)).

**고속 2D deskew 효과가 측정된 적이 없다.** 3D(KITTI)에서는 deskew가 오차를 절반으로 줄였고, 극한 운동 정합에서는 한 자릿수(10배) 개선이 보고됐다 ([KISS-ICP](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf), [Deschênes et al. 2021](https://norlab.ulaval.ca/pdf/Deschenes2021.pdf)). 그러나 검토한 F1TENTH PF 중 어느 것도 deskew를 하지 않으며, 2D 레이싱 속도에서 이를 정량화한 연구도 없다.

**자기유사 트랙의 진행 방향 모호성이 다뤄진 적이 없다.** 자기유사 트랙에서의 잘못된 모드 전역 위치추정, 고속 kidnapping 복구, F1TENTH PF의 재위치 성공률을 정량화한 레이싱 논문은 없다. 그래프 쪽에서도 자기대칭은 Huber loss로 "완화"할 대상으로만 다뤄진다 ([Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)). 오검출이 진행 방향으로 일관된 오프셋을 가질 때, 즉 프로젝트에서 관측한 1.4–1.9 m 사례 같은 경우를 다루는 방법은 없다.

**공분산 일관성(NEES)을 검증한 연구가 없다.** F1TENTH PF, Karto 공분산, 학습 로컬라이저 모두 NEES나 coverage 검증이 없다. Cartographer는 구조상 퇴화를 표현할 수 없다. 퇴화를 인지하는 2D Cartographer나 slam_toolbox 포크도 발표된 것이 없다 ([pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua), [Zhang et al. 2016](https://frc.ri.cmu.edu/~zhangji/publications/ICRA_2016.pdf)).

**슬립과 오도메트리 스케일을 물리적으로 모델링한 사례가 없다.** 모든 F1TENTH 로컬라이저가 sideslip을 모델링하지 않는다. TUM 모델이 고속에서 횡 불확실성을 좁히는 것은 차가 미끄러지는 바로 그 순간에 틀린 prior가 된다. ERPM gain 오차와 슬립 오차를 분리한 정량 연구도 없다. 공식 교정법도 줄자로 잰 거리 비교뿐이다 ([F1TENTH 오도메트리 교정](https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_calib_odom.html), [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)). 오도메트리 입력을 속도로 적분할지 변위 증분으로 받을지가 40 Hz 라이다에서 어떤 차이를 내는지도 평가된 적이 없다.

**상대 차량 가림의 영향이 정량화되지 않았다.** 상대 차량이 1–3 m 앞에서 boxed layout의 전방 beam을 가릴 때의 오차를 측정한 연구가 없다. 탐지된 상대 차량 beam을 마스킹하는 기법도 검토한 스택 중 어디에도 문서화돼 있지 않다.

**레이싱용 변화 지도 구현이 없다.** 명시적 변화 모델(Tipaldi, Sun, DT-NDT-MCL)은 유지보수되는 ROS 2 구현이 없다. slam_toolbox lifelong은 실험 단계다. 학습 지도는 재학습 시간조차 보고하지 않는다 ([Zang et al. 2022](https://arxiv.org/pdf/2209.11925)).

## 권고: Rust 고정 지연 factor graph 로컬라이저, 오도메트리는 '추정할 대상'으로 다룬다

### 프로젝트 자체 예비 결과가 말해 주는 것

이 절은 문헌과 함께 **프로젝트 자체의 예비 결과**(대부분 시뮬레이션, 문헌 아님)를 근거로 쓴다. 해석하면 네 가지 교훈이 나온다. 첫째, libcartographer와 고정 입력에서 동일하게 검증된 Rust Cartographer 2D 포트가 있으므로, 서브맵, Ceres식 scan matcher, BBS, SPA 같은 검증된 부품을 재사용할 수 있다. Cartographer 알고리즘은 Apache-2.0이라 재구현에 걸림이 없다. 둘째, 스택 자체 설정(use_odometry=false)에서 Cartographer와 포트 모두 직선 출발 시 12회 중 6–9회 위치를 잃었고, extrapolator에 휠 오도메트리를 켜자 오차가 약 0.03 m로 정상화됐다. 이는 직선에서 진행 방향이 라이다로 관측되지 않는다는 점, 그리고 정지 상태에서 가속을 예측하지 못하는 등속 extrapolator가 그 방향을 붙잡지 못한다는 점과 일치한다. 즉 **오도메트리 없이는 직선에서 살아남을 수 없다**. 그런데 ForzaETH 결과는 **오도메트리를 단단한 prior로 믿으면 슬립에서 죽는다**는 것을 보여준다. 설계는 이 둘을 동시에 만족해야 한다. 셋째, +2.7%의 오도메트리 속도 스케일 오차가 구동 계층에서 약 35% 출발 과속으로 증폭됐다. 로컬라이저는 지도로 스케일을 추정할 수 있었지만 약 12 m를 관측 주행한 뒤에야 가능했다. 직선이 진행 방향 정보를 주지 않으므로 스케일은 코너에서만 관측된다. 따라서 스케일은 세션 사이에 이월되는 상태로 다뤄야 하고, 출발 시점의 불확실성이 제어 계층에 정직하게 전달돼야 한다. 넷째, 마지막 관측 이후 진행 방향으로 커지는 로컬라이제이션 공분산이 라이브 시뮬레이션에서 NEES 일관성을 보였다. 문헌에는 F1TENTH 공분산의 NEES 검증이 없으므로, 이 결과는 그 자체로 새로운 기여 후보다.

### 권장 아키텍처

핵심 추정기는 Merfels·Stachniss 형태의 **고정 지연 sliding-window factor graph**로 한다. 창은 수 초, 즉 40 Hz에서 100–200 노드 정도로 잡고, 오래된 노드는 prior로 marginalize한다 ([Merfels & Stachniss 2016](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/merfels16iros.pdf)). 버리지 않고 marginalize하는 것이 과신을 막는 핵심이고, 이것이 Cartographer extrapolator와 별도 EKF를 함께 대체한다. 상태는 노드마다 (x, y, θ, v)와 창 전체의 자이로 bias, 그리고 **오도메트리 스케일 s**로 구성한다. s는 이전 세션 추정치와 그 분산을 prior로 받는 느린 random walk 상태다. 이렇게 하면 출발 직후에도 과거 세션의 스케일 정보가 쓰이고, 12 m를 기다리지 않아도 되며, 코너에서 갱신된 s가 다음 세션으로 이월된다.

Motion factor는 둘로 나눈다. 요(yaw)는 자이로를 주 입력으로 쓰고, 명령 조향은 보조로만 쓴다. 명령 조향은 언더스티어 때 체계적으로 틀리기 때문이다. 종방향은 ERPM 속도에 s를 곱해 쓰되, 슬립을 위해 heavy-tailed robust kernel을 적용한다. 휠속도와 자이로·라이다 사이의 불일치 잔차가 커지면 kernel이 자동으로 오도메트리 비중을 낮추는 방식으로, 이는 Kinematic-ICP의 동적 재가중과 같은 생각을 factor graph 안에서 구현하는 것이다 ([Guadagnino et al. 2025](https://arxiv.org/abs/2410.10277)). 횡방향은 0이 아니라 작은 soft lateral slip 자유도로 둔다 ([kinematic_localization](https://github.com/PARKasd/kinematic_localization)). 입력은 속도 적분이 아니라 타임스탬프가 붙은 오도메트리·IMU 측정을 노드 사이에서 preintegrate하는 방식으로 받는다. 그래야 스캔 시각 정렬과 deskew가 같은 궤적에서 나온다.

라이다 측은 두 종류의 factor를 쓴다. 하나는 **로컬 서브맵 front end**다. 최근 수 초의 스캔으로 만든 서브맵과 정합한 상대 포즈 between factor로, 단기 기억 역할을 해서 지도 변화와 상대 차량을 흡수한다. 각 스캔은 자이로 회전과 오도메트리 이동으로 beam 시각별 deskew한다. 다른 하나는 **frozen map unary factor**다. 이 factor의 information matrix는 고정 가중치가 아니라 정합 Hessian의 고유분해에서 얻는다. Zhang 등의 방법처럼 퇴화 방향(직선의 진행 방향)의 정보는 0에 가깝게 만들어, 직선에서 그 방향을 오도메트리와 스케일 상태가 맡게 한다 ([Zhang et al. 2016](https://frc.ri.cmu.edu/~zhangji/publications/ICRA_2016.pdf)). 아웃라이어 처리에는 KISS-ICP식 자가조정 게이트와 kernel(τ=3σ, κ=σ/3)을 써서 고정 임계값을 없앤다 ([Vizzo et al. 2023](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)). 탐지된 상대 차량 beam은 정합 전에 마스킹한다.

자기유사 트랙 대응이 이 설계의 차별점이다. frozen-map constraint를 받아들이기 전에 BBS나 CSM 상관 응답면에서 **진행 방향 다봉성**을 검사한다. 즉 진행 방향으로 1–2 m 떨어진 두 번째 피크가 첫 피크와 비슷한 점수를 가지면 그 constraint는 진행 방향 정보를 갖지 않는 것으로 처리한다 ([Olson 2015](https://april.eecs.umich.edu/pdfs/olson2015scanmatch.pdf)). 남은 constraint는 현재 창 공분산에 대한 Mahalanobis 게이트를 통과해야 한다. 진행 방향 공분산이 마지막 관측 이후 커지도록 설계돼 있으므로, 이 게이트는 "1.4–1.9 m 앞" 같은 오프셋이 공분산 안에 들어올 때만 허용한다. 들어오지 않으면 거부하거나, 몇 노드 동안 max-mixture 형태로 두 가설을 유지한 뒤 결정한다. 1.3 m 점프가 났던 추적 재시작 상황에서는 재시작 직후 공분산이 크기 때문에 이 게이트만으로는 부족하다. 그래서 재시작은 마지막 신뢰 포즈 주변의 국소 PF나 국소 BBS로 하고, 트랙의 진행 방향 좌표(s 좌표)로 표현된 후보 모드를 명시적으로 열거해야 한다. 전역 kidnapping 복구는 ENM-MCL이나 CDDT 기반 PF를 별도 relocalizer로 두고, 결과를 factor graph에 초기값으로만 넘기는 구조가 안전하다 ([Walsh & Karaman](https://arxiv.org/pdf/1705.01167)).

지도 관리는 Dominguez와 Sun의 실증 결과를 따른다. 지도를 **동결된 고정 구조 층**(벽)과 **세션 층**으로 나누고, 세션 층은 포즈 공분산이 충분히 작을 때만 갱신한다 ([Dominguez et al. 2020](https://arxiv.org/pdf/2003.07726), [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)). 저장은 slam_toolbox처럼 원시 스캔과 노드 포즈를 보관해 재래스터화와 재최적화를 할 수 있게 하고, 실행 시에는 Cartographer식 서브맵 격자와 거리장을 쓴다. 거리장은 LaMa처럼 증분 갱신이 가능한 동적 거리맵으로 두어, 세션 층 변경이 실시간으로 반영되게 한다 ([iris_lama](https://github.com/iris-ua/iris_lama)).

"물리 파라미터 + 3개 이하 knob" 목표는 이렇게 맞출 수 있다. 물리 파라미터는 라이다 거리 σ와 beam 각해상도, 스캔 시간, 자이로 노이즈 밀도와 bias random walk, 휠 반경과 ERPM gain prior 및 그 σ, 휠베이스다. 정합 information은 Hessian에서, 아웃라이어 스케일은 자가조정에서 나온다. 남는 knob은 셋이다. (1) 슬립 kernel 스케일, (2) 세션 층의 신뢰도·갱신 임계값, (3) 창 길이다. ForzaETH가 Cartographer에서 4개, SynPF에서 5개 knob을 튜닝한 것과 비교하면 줄어든 수치다 ([Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)). 평가 프로토콜은 Sun 방식의 오프라인 SLAM 참조, scan alignment, 랩타임 σ를 쓰고, 이를 **지도 변화 유무 × 그립 수준(테이프 26 N 대 19 N)** 교차 설계로 반복한다. NEES를 1급 지표로 보고하면 문헌 공백을 직접 메울 수 있다 ([Lim et al. 2024](https://arxiv.org/html/2401.07658v3), [Kümmerle et al. 2009](https://gki.informatik.uni-freiburg.de/papers/kuemmerle_et_al_auro09.pdf)).

## Conclusion

이 비교의 핵심은 문제를 다시 정의하는 데 있다. "필터 대 그래프"는 잘못 고른 축이다. 레이싱카 로컬라이저는 세 가지 서로 다른 모호성과 싸운다. 지도가 틀린 경우(map change), 오도메트리가 틀린 경우(slip, scale), 지도가 진행 방향으로 아무것도 말해 주지 않거나 여러 곳을 동시에 가리키는 경우(straights, self-similarity)다. 기존 방법은 하나씩만 해결한다. PF는 오도메트리 오류에 강하지만 지도 변화에 약하고, Cartographer는 지도 변화에 강하지만 오도메트리 오류와 진행 방향 오매칭에 약하며, lifelong 연구는 지도만 다룬다. 세 모호성을 공분산이라는 하나의 언어로 표현하는 추정기가 다음 단계다. 진행 방향으로 커지는 공분산, 퇴화 방향 정보가 0인 frozen-map factor, 상태로 추정되는 스케일, 그리고 다봉성을 거르는 gating이 그 구성 요소다.

프로젝트에는 이미 그 출발점이 있다. 검증된 Rust Cartographer 부품과 NEES 일관성을 보인 진행 방향 공분산이다. 남은 위험은 시뮬레이션과 실차의 차이다. 슬립, 실제 ERPM 스케일 드리프트, 실제 지도 변화는 시뮬레이션에서 충분히 재현되지 않는다. 따라서 이 설계가 실제로 더 견고한지는 지도 변화 × 그립 교차 실험을 실차 데이터에서 돌려야만 판정할 수 있다. 그 실험 자체가 현재 문헌에 없는 결과다.
