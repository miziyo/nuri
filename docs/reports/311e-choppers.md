# 311e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/choppers.jl`: `OneQuadrantChopper` (class A, B), `TwoQuadrantChopper`
  (1·2사분면, 1·4사분면), `FourQuadrantChopper` (전 브리지). 311d `DCDCConverter`와 스위치 조립 함수를 재사용한다.
- `packages/NuriNetwork/src/lib_electrical/case_registry_311e.jl`: 케이스 파일 type 3개.
- `benchmarks/lib_electrical/choppers_fixtures.jl`: 시험 모델 C1~C5와 연결표 기준해.
- `benchmarks/lib_electrical/bench_choppers.jl`: 기준해 비교 (Simscape CSV가 있으면 그것도).
- `packages/NuriNetwork/test/lib_electrical/choppers.jl`: 배치, 입력 검사, 등록, 기준해 (BDF).

## 테스트 결과

단위 시험 22개 통과. 기준해 상대 오차: DOPRI5 (최대 걸음 10 µs) 최대 2.3e-11 (C5), BDF 최대 1.7e-9 (C4).
작업 폴더 전체 시험 1622 통과, 정리 규칙 시험 10827 통과.

## 명세와 다른 점

- 문서는 회로를 그림으로만 준다. 연결은 교과서 표준 초퍼 회로로 두었다. Two-Quadrant 1·4사분면의 다이오드는 문서가
  "스위치마다 보호 다이오드"라고 쓰지만, 역병렬이면 4사분면 동작이 안 되므로 교차 다이오드 (1− → 2+, 2− → 1+)로 두었다.
- Four-Quadrant 보호 다이오드 기본값은 문서에서 None과 "no dynamics"가 엇갈린다. 여기서는 있음 (`protection_diode=true`).
- Averaged Switch, 전기 게이트 포트, 전하 동특성 다이오드, PWM 등가 모델, 열 포트는 없다.

## 겪은 문제

없음 (311d 기준해 틀을 상태 [i_L, 1]로 줄여 그대로 썼다).

## 질문

- Simscape 회로 연결 (특히 1·4사분면 다이오드 위치, class B 방향)은 MATLAB 결과로 확인이 필요하다.
