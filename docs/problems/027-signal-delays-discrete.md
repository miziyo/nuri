# 027 작업 중 겪은 문제와 해결

작업 027(Simscape Foundation 물리 신호: 지연, 주기 추정, 이산, 난수, Repeating Sequence)의 준비, 구현, 검수에서 겪은 문제를 기록한다.

상태의 뜻: **해결**(다시 생기지 않게 고침), **받아들임**(이유를 적고 그대로 둠), **우회**(원인은 남았지만 다른 방법으로 피함), **결정 대기**(사용자가 정해야 함).

## 준비 조사 (2026-11-30)

| 항목 | 확인한 것 |
|---|---|
| 지연 (Constant/Variable Delay) | 식은 `Y == delay(U, DelayTime, History = InputHistory, MaximumDelay = …)`. 사인 입력(1.3 Hz)을 0.23 s 늦춘 Simscape 결과의 오차가 허용 오차를 따르지 않는다: ode45 rtol 1e-4·1e-7에서 3.3e-3, 1e-10에서 5.1e-4, ode15s 1e-4에서 6.4e-4, 1e-7에서 3.1e-4. ode15s rtol 1e-10은 "지연 표현식 내역에 대한 메모리 예산이 충분하지 않습니다" 오류로 멈춘다 |
| 주기 추정기 (Constant Offset, RMS, Harmonic 2개) | 식은 `integ(expr, T)` (T = 1/f0의 이동 적분). Simscape 출력은 t < T에서 0이다 (0부터 적분, 처음 값 연장, 해석적 연장 가정이 모두 맞지 않음). ode15s rtol 1e-8에서 최소 걸음 위반 경고가 이어지고, 1e-10은 지연 메모리 부족 오류로 멈춘다 |
| 이산 (Asynchronous Sample & Hold) | `when edge(T > 0)`에서 `y_held = U`. 처음 값 Y0 |
| Counter, Random Number, Uniform Random Number, Repeating Sequence | 내부 구현이 보호된 `simscape_internal` (`.sscp`)라서 식을 읽을 수 없다. 출력으로 동작을 알아낸다 |
| 난수 수열 | Simscape PS Random Number (평균 0, 분산 1, 씨앗 0)의 표본이 MATLAB `rng(0, 'v4'); randn`과 같다 (1.165, 0.6268, 0.07508, 0.3516, −0.6965). PS Uniform Random Number (씨앗 0)는 MATLAB 옛 균일 생성기(씨앗 0: 0.2190, 0.0470, 0.6789, 0.6793, 0.9347)와 같다. 표본 시간 0.1 s에서 첫 표본이 0.05 s와 0.15 s 기록에 함께 나온다 (첫 갱신 시각을 더 확인해야 한다) |

## 요약 표

| 번호 | 단계 | 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|---|---|
