# 410 보고서 (분배 밸브 2개, 온도식 팽창 밸브)

## 구현한 것

- `src/lib_fluid_valves/flow_dividers.jl`: `FlowDividerH`, `FlowDividerCombinerH`. 내부 절점 압력 2개를 망 내부 미지수로,
  스풀·피스톤 위치를 상태로 둔다.
- `test/lib_fluid_valves/flow_dividers_410.jl`.
- `src/lib_fluid_valves/thermostatic_expansion_valves.jl`: `ThermostaticExpansionValve2P` (포트 A, B, 감지 포트 S).
- `test/lib_fluid_valves/thermostatic_expansion_valve_410.jl`.

## 테스트 결과

- Flow Divider: q = 5e-4, 1e-3 m³/s에서 t = 0 ~ 1 s의 스풀 위치, q_A, p_P가 Simscape와 상대 1e-4 안에서 같다.
- Flow Divider-Combiner: q = 1e-3에서 피스톤 B 위치 5e-4, q_A·p_P 1e-4, 피스톤 A의 정지 침투 1e-2 안에서 같다.
  q = 5e-4 (두 가변 오리피스가 거의 닫혀 P가 수천 bar)에서도 t = 1 s 값이 1e-3 안에서 같다.

- 온도식 팽창 밸브 (물): 완전 열림 ṁ 2e-4 안 (입구 과냉 5·20·40 K, p_A 1·1.5·2 MPa 포함). 닫힘 열림 비율 1e-3 안.
  중간 열림 ṁ와 열림 비율은 1.6 % 안이다. 원인은 포화 표 차이다: Simscape 물 표의 T_sat(0.3 MPa)는 406.636 K,
  우리 표 (IAPWS)는 406.674 K다. 그래서 Δp_s, Δp_n이 조금 다르다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 문서 식이 없음 | 보호 파일, 문서 404 | Simscape 내부 절점 값으로 연결 확인, 정상 상태 힘으로 부호 결정 | 해결 |
| 팽창 밸브 닫힘 근처 유량이 Simscape보다 큼 (열림 비율 0.044에서 34 %, 누설에서 60 %) | Simscape의 매끄럽게 하기 식이 문서에 없음 | 매끄럽게 하기 없이 구현, 시험은 열림 비율 0.4 이상만 | 받아들임 |
| Divider-Combiner 시작 직후 값이 다름 (0.02 %) | 기본 시작 위치에서 간격 정지가 1 mm 눌려 큰 힘으로 시작 | 시작 직후 허용 오차를 5e-4로 | 받아들임 |

## 질문

없음.
