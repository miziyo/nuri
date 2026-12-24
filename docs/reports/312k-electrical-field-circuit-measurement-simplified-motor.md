# 312k 보고: 계자 회로, 기계 측정 블록 3종, Simplified Induction Motor

Electrical 238 → 243/285. 식 출처는 PC Simscape 측정 (docs/problems/312k-pc-probe.md, 스크립트
benchmarks/matlab/lib_electrical_312k_probe.m)이다. 블록 원본 (.sscp)은 열지 않았다.

## 만든 것
- `SynchronousMachineFieldCircuit` (synchronous_machine_field_circuit.jl): 계자 단자 (fd+, fd−) 사이 이상 전압 원천과 전류계.
  입력 Efd, 출력 Ifd. `unit=:pu`이면 기준 I_b와 E_b (E_b I_b = R_fd S/L_adu², 기준 출처 `base_source=:current|:voltage`)로
  나눈다.
- `MachineMeasurement` (machine_measurement.jl): Synchronous Machine Measurement (`machine=:synchronous`, 출력 19),
  Simplified Synchronous Machine Measurement (`:simplified_synchronous`, 20), Induction Machine Measurement (`:induction`, 16).
  포트·상태가 없는 회로망 부품이다. 입력은 단자 값 (v_a, v_b, v_c, v_n, i_a, i_b, i_c, ω, τ, 그리고 θ, v_fd, i_fd 또는 θ, E)이고
  출력은 `output` 번째 pu 값 하나다. 단순 동기기 변환 각은 θ + π, 유도기는 2πF t.
- `SimplifiedInductionMotor` (simplified_induction_motor.jl): 정상 상태 등가 회로 + 회전자 속도 상태 하나. 정격 매개변수화
  (기본, 자화 가지 없음)와 회로 매개변수화. 미끄럼 0에서도 나누지 않는 꼴.
- CLI 등록: `simplified_induction_motor`, `synchronous_machine_field_circuit`, `machine_measurement` (case_registry_312k.jl).

## 결과 (한계 1e-5 그대로)
| 시험 | 기준해 | Simscape |
|---|---|---|
| 유도 전동기 M1 (무부하, 동기 속도에 다가감) DOPRI5 / BDF | 1.0e-10 / 3.4e-9 | 2.2e-8 / 2.3e-8 |
| 유도 전동기 M2 (0.05 s에 0.2 N·m) DOPRI5 / BDF | 2.2e-12 / 1.3e-10 | 4.0e-11 / 9.7e-11 |
| 계자 회로 F1 (SI), F2 (pu) | 1.9e-9 | 1.9e-9 |
| 측정 블록 round rotor / simplified / induction (모든 출력) | — | 4.6e-11 / 6.3e-11 / 6.6e-12 |

## 겪은 문제
- 계자 회로 시험 회로에서 전류계를 저항과 병렬로 이어 저항을 단락시켰다 (오차 0.288). 직렬로 고쳤다.
- 유도 전동기 M1 BDF가 rtol 1e-10에서 1.6e-7 → 무부하로 동기 속도에 다가가며 미끄럼이 작아 상대 오차가 커진다. 시험 rtol 1e-12.
- 유도기 측정 토크 출력 부호: Simscape 출력은 축으로 들어가는 토크 τ_R/T_b 그대로다 (처음에 반대로 둠).

## 남은 일
- DC Cable (312l): PC 측정에서 Simscape 특성 어드미턴스가 비대칭·비수동적이라 심선 전류는 1e-5로 맞출 수 없다.
  물리 이론 (동축 심선·외피·외장, 표피 효과, 땅 귀로)으로 만들고 맞는 것 (도착 시각, 주 모드)과 맞지 않는 것을 문서와
  comparison_coverage 남은 차이에 적는다 (코디네이터 결정).
