# 311d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/dc_dc_converters.jl`: 공통 합성 부품 `DCDCConverter`와 생성 함수
  `BuckConverter`, `BoostConverter`, `BuckBoostConverter` (비동기·동기·반전·4스위치, 스위칭 소자 5종, RC 스너버).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311d.jl`: 케이스 파일 type `buck_converter`, `boost_converter`,
  `buck_boost_converter`.
- `benchmarks/lib_electrical/dc_dc_converters_fixtures.jl`: 시험 모델 K1~K5와 연결표 기준해.
- `benchmarks/lib_electrical/bench_dc_dc_converters.jl`: 기준해 비교 (Simscape CSV가 있으면 그것도).
- `packages/NuriNetwork/test/lib_electrical/dc_dc_converters.jl`: 배치, 입력 검사, 등록, 기준해 (BDF).

## 테스트 결과

단위 시험 24개 통과. 기준해 상대 오차: DOPRI5 (최대 걸음 10 µs) 최대 6.7e-11 (K2), BDF 최대 4.8e-9 (K4).
작업 폴더 전체 시험 1600 통과, 정리 규칙 시험 10761 통과.

## 명세와 다른 점

- 문서는 회로를 그림으로만 준다. 연결은 교과서 표준 회로로 두었다 (1−와 2−는 같은 마디, 반전 Buck-Boost 출력은 음수).
  311g에서 Simscape와 비교해 연결이 맞음을 확인했고, 비동기형 스위치 보호 다이오드를 더했다 (K1~K5 최대 7.8e-9).
- 동기형 보호 다이오드는 모든 스위치에 둔다 (Buck 문서는 S2만 언급).
- Averaged Switch, 전기 게이트 포트 (G+, G−), 전하 동특성 다이오드 (역회복)는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| K5 (4스위치)와 이상 스위치 Boost가 DOPRI5에서 오차 9e-2 | 걸음이 스위칭 주기보다 길면 한 걸음 안에서 켜졌다 꺼지는 보호 다이오드 사건을 놓친다 | 벤치 DOPRI5 최대 걸음 10 µs | 우회 |
| K2 (IGBT) 두 풀이기 모두 6e-8 | t = 0에 게이트가 켜져 있어도 IGBT는 v > V_f가 될 때 (약 1.3 ns 뒤) 켜진다. 기준해는 게이트만 봄 | K2에 반대 게이트 (t = 0에 꺼짐) | 해결 |
| 기준해 다이오드 모드가 멈추지 않음 | i_L = 0에서 다이오드 감시 값이 반올림 크기로 0 근처를 오감 | 이분법으로 찾은 다이오드는 바로 뒤집고, 정착 검사에 1e-12 여유 | 해결 |

## 질문

- Simscape 회로 연결 (특히 Buck-Boost 반전형 출력 극성, 동기형 보호 다이오드 위치)은 MATLAB 결과로 확인이 필요하다.
