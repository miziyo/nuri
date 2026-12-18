# 300 Electrical 수동 소자 기본

작업 폴더 `lib_electrical`의 첫 작업이다. Simscape Electrical `Passive` 절의 단순 소자 10개를 묶었다.

## 블록

| Simscape Electrical 블록 | Nuri | 식 |
|---|---|---|
| Resistor | Foundation `Resistor` | v = R i (같은 식) |
| Capacitor | Foundation `Capacitor` | v = r i + v_c, i = c dv_c/dt + g v_c (같은 식) |
| Inductor | Foundation `Inductor` | v = r i_L + l di_L/dt, i = g v + i_L (같은 식) |
| Variable Capacitor | `VariableCapacitor` | 전하 Q 상태, v_c = Q / max(C, C_min), v = r i + v_c, dQ/dt = i − g v_c |
| Variable Inductor | `VariableInductor` | 자속 Φ 상태, i_L = Φ / max(L, L_min), i = i_L + g v, dΦ/dt = v − r i_L |
| Potentiometer | `Potentiometer` | R₁ = max(x R, R_min), R₂ = max((1 − x) R, R_min), x ∈ [0, 1] |
| Constant Current Load | `ConstantCurrentLoad` | v ≥ V_min: i = I, 아래: i = I v / V_min |
| Constant Power Load | `ConstantPowerLoad` | v ≥ V_min: i = P / v, 아래: i = P v / V_min² |
| Varistor | `Varistor` | 구간 선형 (V_c, R_off, R_on) 또는 거듭제곱 i = v/R_off + sign(v) I_ref (|v|/V_ref)^α |
| Incandescent Lamp | `IncandescentLamp` | R(T) = R₀ (1 + α (T − T₀)), C_th dT/dt = v i − (T − T₀)/R_th, 정격점에서 R_th, C_th |

## 식의 출처

`.ssc` 원본은 아직 클라우드에 없다 (PC 복사 대기). 이 작업의 식은 Simscape Electrical 문서의 블록 설명을
우리 기호로 다시 쓴 것이다. PC 큐에 `lib_electrical_block_parameters()`를 올려 ee_lib와 batt_lib의
매개변수 이름, 기본값, 원본 파일 이름을 받는다. 받으면 매개변수화 선택지 차이를 확인하고 고친다.

## 시험 모델 (`benchmarks/lib_electrical/passives_fixtures.jl`)

- P1 가변 커패시터: 정전류 충전, C(t)가 줄다가 C_min에서 잘린다.
- P2 가변 인덕터: 정전압, L(t)가 줄다가 L_min에서 잘린다.
- P3 퍼텐쇼미터: 와이퍼 위치 x = 1.2 t (1을 넘으면 자름), 와이퍼 부하 500 Ω.
- P4~P7: 사인 원천 + 직렬 저항 + 시험 부하 (정전류, 정전력, 구간 선형 바리스터, 거듭제곱 바리스터).
- P8 백열등: 12 V 직류의 돌입 전류 (10 A에서 정격 1 A로).

## 기준해

- P1~P6: 닫힌 해. P7: 시각마다 이분법. P8: 열 균형 식을 DOPRI5 (rtol 1e-12)로 푼다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다.
- Simscape 기록 CSV가 생기면 상대 오차 1e-5 안에 든다 (CSV가 없으면 건너뛴다).
- 케이스 파일 `examples/lib_electrical/potentiometer_ramp.toml`의 결과가 Julia API 결과와 같다.
