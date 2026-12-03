# 트랙 지도

[English](MAPS.md)

차는 지도를 한 폴더 `cars/<차>/maps/`에 둡니다(컨테이너의 `UR_MAPS_DIR`; 없으면 노드들은
`stack/stack_master/maps/`를 읽습니다). 트랙마다 폴더 하나:

| 파일 | 만드는 것 | 쓰는 것 |
|---|---|---|
| `<이름>.pbstream` | SLAM (Save SLAM map as) | SLAM 위치 추정 |
| `<이름>.pgm`, `<이름>.yaml` | SLAM | ur-pit에 보이는 지도, 해상도와 원점 |
| `<이름>.png` | Clean map + raceline (정리한 지도) | 레이스라인, 장애물 필터 |
| `global_waypoints.json` | Clean map + raceline | 트랙, 계획, 제어 |
| `speed_scaling.yaml`, `ot_sectors.yaml` | Clean map + raceline (기본: 구간 둘), 그다음 튜닝 | 트랙, 계획 |

## 대회장에서 (ur-pit)

1. CONTROL BOARD: 2D 라이다, VESC, IMU, TF, 게임패드, 게이트를 켜고 `slam_mode` = `mapping`으로 2D SLAM을 켭니다.
2. 게임패드로 천천히 한두 바퀴. RACE에서 지도가 자라는 게 보입니다.
3. TUNE & MAPS > Map tools > **Save SLAM map as** `<이름>` (영문, 숫자, - _).
4. `<이름>`으로 **Clean map + raceline**. 랩 시간과 경고가 나옵니다. "Problem not solvable"이면 안전 폭을 줄입니다
   (좁은 트랙: 0.5 m). "infield hole"이 1이 아니면 지도가 닫힌 루프가 아닙니다(벽 틈, 덜 그린 곳): 빠진 곳을 다시
   달리고 다시 저장합니다.
5. TUNE & MAPS: map = `<이름>`, vars `slam_mode` = `localization`, Apply(SLAM과 트랙이 다시 켜짐).
   고른 것은 재부팅 뒤에도 남습니다(`state_file`).
6. RACE: 레이스라인이 트랙 위에 있는지 보고, SLAM이 위치를 못 잡았으면 Initial Pose로 시작 위치를 줍니다.
7. 속도 구간은 ROS > Params(`/speed_sector_tuner`, 차가 멈췄을 때)나 주행 중 속도 상한으로 맞춥니다.

## 손으로 (ur-pit 없이)

```bash
ros2 param set /slam_node map_output /work/unicorn-rs/cars/unicorn3/maps/hall/hall
ros2 service call /slam/write_map std_srvs/srv/Trigger
ros/.install/lib/unicorn_nodes/unicorn-maketrack --maps cars/unicorn3/maps --map hall --safety 0.8
```

정리 옵션은 `unicorn-maketrack --help`. unicorn3 기록(2026-12-01, 120 s)으로 시험: 서브맵 40개, 안쪽 섬 하나,
안전 폭 0.5 m에서 레이스라인(1.0, 0.8 m는 안 맞음: 길 폭 0.5-1.5 m), 랩 7.9 s 추정. 기록 재생에서 스택 전체가
따라감(횡오차 중앙값 0.25 m).
