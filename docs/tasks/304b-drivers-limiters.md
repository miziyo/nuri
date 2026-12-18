# 304b Electrical 게이트 구동기, Current Limiter, Optocoupler

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Gate Driver | `GateDriver` | 논리 1·0 문턱 (히스테리시스), 켜짐·꺼짐 지연, e_G − e_S = V + R q (높음: V_on, R_on, 낮음: V_off, R_off) |
| Half-Bridge Driver | `HalfBridgeDriver` (합성: 위 `GateDriver`, 아래 반전 `GateDriver`) | 위: 켜짐 t_dLH, 꺼짐 t_pHL. 아래: 켜짐 t_dHL, 꺼짐 t_pLH |
| Current Limiter | `CurrentLimiter` | i = i_LIM tanh(4 v/v_LIM) + g_LIM v, 비대칭·가변 한계, 열 포트 m dT/dt = v i + Q_H |
| Optocoupler | `Optocoupler` | 입력 지수 LED (`JunctionDiode`), 출력 C → E 전류 CTR I_d |

## 지연 구현

지연은 상태 s (지연 중에만 ds/dt = 1)로 잰다. 지연은 시작하면 끝까지 간다. 그래서 k번째 지연이 끝날 때 s는
끝난 켜짐 지연 수 × t_on + 끝난 꺼짐 지연 수 × t_off와 같고, 모드 phase + 4k가 그 목표를 정한다.
감시 함수는 하나 (전환 요구, 방향 +1)다.

## 식의 출처와 가정

MathWorks 문서 페이지 (구동기는 말로 된 설명뿐이다). 가정:
- 지연 중에 입력이 되돌아가도 지연은 끝까지 가고, 그 뒤 반대 방향 지연이 바로 시작된다.
- Half-Bridge Driver의 지연과 데드 타임은 모두 입력 가장자리부터 잰다.
- 시작은 출력 낮음이다. 시작 때 입력이 켜짐 조건이면 켜짐 지연 뒤에 켜진다.
- 고장 (State fault) 선택지는 없다. Optocoupler 접합 용량은 0이다.

## 시험 모델 (`benchmarks/lib_electrical/drivers_limiters_fixtures.jl`)

- B1: Gate Driver, 1 µF 게이트, u = sin(2π 1 kHz t), 지연 50/30 µs.
- B2: Half-Bridge Driver 전기 입력, PWM = 2.5 + 2.5 sin, 데드 타임 60 µs, 전파 지연 20 µs.
- B3: Current Limiter 대칭, 비대칭, 가변, 열 포트.
- B4: Optocoupler, LED 3 V 사인 입력, 출력 5 V·1 kΩ.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다. 모드 바뀜 수 B1 12, B2 24.
