# 037 준비 메모 — Simscape Driveline Rotational / Translational Detent

출처: 문서 `sdl/ref/rotationaldetent.html`, `translationaldetent.html` (R2026b, 2026-12-02 읽음). 소스 `rotational_detent.sscp`는 암호화되어 있다. 문서에는 토크·힘 곡선의 식이 없다 (그림뿐). 아래는 검은 상자 시험 (`detent_sweep.m`: 각속도 원천 → 토크 센서 → Detent R, C는 기준) 결과다.

## Rotational Detent (포트 R = LConn1, C = RConn1)

상대각 φ = φ_R − φ_C (상태, 처음값 phi0), ω = ω_R − ω_C. R에서 C로 전달하는 토크 (센서 부호, φ > 0에서 양수):
τ = τ_d(φ) + μ_visc ω + r_f T_peak tanh(4ω/ω_thr)

1. 노치 곡선 (by peak torque and notch width): x = d / (W/2), d는 노치 중심에서 잰 각 (아래 감기 규칙), W = 노치 폭.
   - 조각마다 직선. 꺾이는 점 x = 0, ±1/6, ±1/3, ±1/2, ±2/3, ±5/6, ±1, 값 0, ±0.25, ±0.75, ±1, ±0.75, ±0.25, 0 (× T_peak). |x| > 1은 0.
   - 문서의 "토크와 기울기가 연속"은 틀렸다 (기울기가 1.5, 3, 1.5배로 꺾인다).
   - 시험 A (기본, W 5°, T 0.25), C (W 12°, T 0.7): 최대 차이 반올림 수준.
2. 마찰: μ_visc ω + r_f T_peak tanh(4ω/ω_thr). 시험 B (ω_thr = 1 rpm, 90°에서 ω −0.5 → 0.5): 최대 차이 6.9e-17. 표 방식의 T_peak는 "표의 최대 크기"일 것 (확인할 것).
3. 노치 배치:
   - 같은 간격 (regular): 중심 k · 360°/N (k = 0..N−1). 시험 D (N 3, W 10°, φ −400 → 400°): 2.3e-12.
   - 각 벡터 (vector): 주어진 중심. 시험 E ([-40, 0, 30, 85], W 6°): 8.8e-13.
   - 감기: d = mod(φ − 중심 + 180°, 360°) − 180°. 감지 않으면 시험 D가 0.24만큼 다르다.
4. 표 방식 (tlu): 표 [rel_phi_vector, torque_vector]의 보간, 범위 밖 0 (기본 표는 끝 값이 0이라 외삽 규칙은 아직 모름).
   - linear: 선형 보간. 시험 F: 2.2e-14.
   - smooth: modified Akima (makima). 시험 G: 3.2e-14 (pchip 0.027, akima 0.013은 아님).
5. 표의 범위 밖 (시험 H, 끝 값 −0.3, 0.4): 끝 값을 유지한다 (nearest). 최대 차이 1.8e-14. 0으로 두거나 선형 외삽하면 0.4, 0.75만큼 다르다. 그래서 노치 중심에서 멀어도 끝 값의 토크가 남는다 (Simscape 그대로).
6. 표 방식의 마찰 기준 T_peak = max |torque_vector| (시험 I: 0.4로 5.6e-16, 0.3이나 0.25는 1e-3 이상 다름).

## Translational Detent (포트 R = LConn1, C = RConn1)

- by peak force and notch width: 회전과 같은 조각 직선 곡선 (x = d/(W/2), 힘 [N], 위치 [m]). 시험 J (T 7 N, W 50 mm): 2.0e-13.
- 마찰: μ_visc v + r_f F_peak tanh(4v/v_thr). 시험 K (v_thr 0.02 m/s): 5.3e-16.
- 노치는 하나 (중심 0), 배치 매개변수와 감기가 없다.
- by table lookup: 회전과 같을 것 (확인할 것). by geometry (공, 원뿔 노치, 네 영역): 아직 시험하지 않았다.

## 범위 제안 (037)

- Rotational Detent: 두 매개변수화 (peak/width, 표 linear·smooth), 두 배치 (regular, vector), 마찰.
- Translational Detent: peak/width와 표. geometry 방식은 다음 작업 (검은 상자 시험이 더 필요하다).
- 꺾임 (조각 직선 곡선, 선형 표)은 상태 φ의 함수다. 감시 함수를 둘지는 시제품의 정확도와 속도로 정한다 (025의 교훈: 꺾임 감시 함수가 속도와 정확도에 영향).
