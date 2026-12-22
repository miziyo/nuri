# 211 Belt Pulley, Motor & Drive 포화 순서

보호 `.sscp` 블록. 문서 식과 PC MATLAB 탐침 (2026-12-22)을 따른다.

- Belt Pulley `BeltPulley`: 포트 (S, A, B, C). 장력 F_A, F_B가 내부 미지수. 속도식
  −β V_A = V_C − R ω − β V_rel, V_B = V_C + R ω + β V_rel. 흐름 q_S = −R (β F_A + F_B) + b ω, q_C = β F_A − F_B
  (일률 보존). 이상 벨트 (V_rel = 0)와 연속 마찰 (캡스턴 −β F_A = F_B exp(−β sgn(F_B) μ tanh(4 V_rel / v_th) θ)).
- Motor & Drive: 탐침대로 지연이 먼저, 포화가 나중 (지연 상태는 포화하지 않음). 208은 포화 뒤 지연이었다.

## 미룸

- Belt Pulley Modal 마찰 (정지·미끄럼 모드 사건), 원심력, V 벨트, 풀리 관성·병진, 장력 검사.

## 시험

- 단위 `test/lib_driveline/probe_fixes.jl` 211 절. 벤치 K8 (이상 벨트), K9 (연속 마찰), K6 (새 포화 순서).
