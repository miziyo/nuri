# 320e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/cooling_plates.jl`: `BatteryCoolingPlate`, 겹침 무게, 채널 줄, 관 연결표,
  `add_component!` 펼치기 (목록 꼴과 케이스 파일용 가변 인자 꼴).
- `case_registry_320e.jl`: 케이스 파일 type `battery_edge_cooling`, `battery_parallel_channels`, `battery_flat_channels`.
- `benchmarks/lib_electrical/cooling_plates_fixtures.jl`, `bench_cooling_plates.jl`: Q1~Q3.
- `packages/NuriNetwork/test/lib_electrical/cooling_plates.jl`.

## 테스트 결과

단위 시험 24개 통과. 기준 망과의 상대 오차 (BDF rtol 1e-8): Q1 0, Q2 5.3e-11, Q3 8.6e-11.

## 명세와 다른 점

- Simscape 냉각판 관은 동적 압축성을 끈다. Nuri `PipeTL`에는 압축성 없는 모드가 아직 없어 압축성을 켠다.
- 두 면일 때 판 온도 출력은 두 시트 평균 대신 시트 1, 시트 2 요소 온도를 차례로 낸다.
- 출력은 센서 부품으로 낸다 (`sensors=false`면 없음).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| DOPRI5가 t = 0에서 걸음이 너무 작음 | 작은 관 (부피 ~4e-7 m³)의 압력 동특성이 강성 | 시험과 벤치마크는 BDF만 씀 | 우회 |
| U자 채널 짝수 채널 요소가 막힌 관이 됨 | 원본 연결 그대로 옮김 | 원본대로 두고 MATLAB 유량 0 확인을 기다림 | 결정 대기 |

## 질문

없음
