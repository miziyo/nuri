# 312h: 기계·선로·필터·래치를 Simscape 기록에 맞추기

## 범위
정확도 점검 스레드의 docs/problems/173-pc-electrical-rest-comparison.md ④ 묶음 (24~29번, 커밋 e848aa0c)과 래치·플립플롭
(11번 일부, 15번)을 고친다. 312g처럼 Simscape 방식을 기본으로 하고 예전 Nuri 방식은 키워드로 남긴다. 틀렸던 사례의
CSV를 함께 넣는다. 기준해는 173-reference-changes.diff의 바꾼 줄을 반영했다. 점검 스레드 부탁 세 가지도 반영했다.

## 고친 식과 선택지
| 번호 | 블록 | 기본 (Simscape) | 예전 방식 선택지 |
|---|---|---|---|
| 24 | Average-Value Inverter (Three-Phase) | 꺼진 뒤에도 직류 쪽 컨덕턴스 P_fixed/V_on² | `off_state_conductance=false` |
| 25 | Passive Harmonic Filter | 동조 가지 R = 1/(n ω₀ C Q_f), 기본 기생 값 R_C 1e-4 Ω, G_L 1e-6 S (기록 맞춤 추정) | `tuned_reactance=false`, 기생 키워드 |
| 26 | Transmission Line (Three-Phase) | 마디마다 용량 행렬 하나 + 공유 기생 저항 (끝 R_p/N, 가운데 2R_p/N), 부품 `EETransmissionLineShunt` | `shared_parasitic_resistance=false` |
| 27 | PMSM (Single-Phase) | θ_s는 기계각: 전기각 오프셋 p θ_s | `mechanical_standstill_angle=false` |
| 28 | Synchronous Machine Model 2.1 (fundamental) | 표준 값은 d축 두 회로 식의 정확한 근 (아래) | `exact_time_constants=false` |
| 29 | Induction Machine (Single-Phase) | 속도 문턱을 넘은 뒤, 분상은 ψ_ds, 기동·운전 용량은 i_ds가 0을 지날 때 기동 가지를 끊음 | `zero_crossing_switch=false` |
| 176 | Delta-Connected Load (와 같은 가지를 쓰는 Wye-Connected Load, RLC (Three-Phase)) | 병렬 구조 (`:parallel_RC`, `:parallel_LC`)의 기생 r은 병렬 묶음 전체 앞에 직렬 | `bundle_series_resistance=false` (r은 축전기에만) |
| 11 | D Latch, D Flip-Flop | !Q 포트는 이상 전압 clamp(V_OL + V_OH − v_Q, V_OL, V_OH) (출력 저항·지연 없음) | `ideal_complement=false` |

28번 식: 개방 회로 시간 상수 T₁ > T₂는 s² − (a + b) s + a c = 0의 근이다. a = (L_adu + L_fd)/(ω_b R_fd),
b = (L_adu + L_1d)/(ω_b R_1d), c = (L_1d + L_adu ∥ L_fd)/(ω_b R_1d). 단락 T₃ > T₄는 L_adu 자리에 L_adu ∥ L_l을 넣는다.
T'_d0 = T₁, T''_d0 = T₂, 1/X'_d = (1/X_d)[1 − (1 − T₁/T₃)(1 − T₂/T₃)/(1 − T₄/T₃)]. X''_d와 q축은 고전 식 그대로다.
`parameterization=:standard`의 역변환은 고전 식이다 (바꾸지 않음).

29번 구현: 모드 0 = 기동, 2·3 = 문턱을 넘어 0 지남을 기다림 (넘은 순간 기다리는 값의 부호), 1 = 끊김. 감시 함수 둘은
모두 상승 방향이다 (모드 정리가 양수 감시 함수를 바로 next_mode로 바꾸므로, 부호 상태를 모드에 담는다).

11번 구현: !Q 전류를 내부 미지수 하나로 둔다. clamp 때문에 `is_linear`가 false다 (true면 회로망이 야코비안을 고정해
!Q가 1e-3 틀렸다).

## 점검 스레드 부탁
0. docs/problems/176 (306b T2): Delta-Connected Load 병렬 RC의 기생 r 위치. 기준식은 176-reference-changes.diff대로 바꿨다.
   Wye-Connected Load와 RLC (Three-Phase)는 같은 가지 코드라 같이 바뀐다. 이 둘의 병렬 RC·LC + r 사례 Simscape 기록은 아직
   없다. benchmarks/compare/comparison_coverage.jl의 STILL_DIFFERENT에서 이번에 맞춘 블록을 지웠다.
1. Model 2.1·GENTPJ (bench_synchronous_machines_subtransient)와 단상 유도기 (bench_induction_machine_single_phase) 벤치가
   Simscape 기록을 읽어 1e-5로 판정한다.
2. transmission_line_three_phase S1의 C1을 0.013 µF/km로 바꿨다 (0.012는 정상 성분 속도가 빛보다 빨라 Simscape가 거부).
3. 고조파 필터 기생 값은 기록 맞춤 추정이라 1e-4 정도가 남는다. 한계를 넓히지 않고 그 CSV (S1, N1, D1, H1)를 넣지 않았다.

## 고치지 못한 것
- S-R Latch S4 (0.98): R > V_IL이면 Q = 0, 아니면 출력이 f(S) = clamp((v_S − V_IL)/(V_IH − V_IL), 0, 1)을 출력 단 지연으로
  따라가다가 잡혀 1이 된다. 연속 부분은 기록과 1e-4로 맞다. 잡히는 순간은 f(S) 0.5도, 출력 전압 한 값도 아니다 (두 사건에서
  v_Q 2.08 V, 2.13 V, f(S) 0.44, 0.59). 내부 되먹임 식을 모른다. CSV를 넣지 않았다.
- D Flip-Flop S1·S2 (0.98): 클록 전환점이 D 전압에 따라 달라진다 (173 15번, PC도 미확정). !Q 고침은 들어갔다. CSV를 넣지 않았다.

## 벤치마크·시험 바뀜 (Simscape 한계 1e-5 그대로)
- 3상 선로: 기준해 DOPRI5 한계 1e-10 → 3e-9 (마디 용량 행렬 꼴의 적분 오차, rtol 1e-12면 1.2e-11). 단위 시험도 같다.
- 고조파 필터 기준해는 BigFloat로 푼다 (Float64 마디 풀이 바닥이 3.6e-6이었다).
- 순차 논리: Simscape 비교에서 t = 0 한 점을 뺀다. Simscape는 시작 때 출력 용량 전압을 부하가 걸린 값으로 맞추고 Nuri는
  V_OL에서 시작한다.
