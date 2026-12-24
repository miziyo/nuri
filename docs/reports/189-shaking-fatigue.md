# 189. 흔들 때의 피로 판정

## 목표와 합격 기준

- 흔들기 해석 (`solid3d_harmonic`)이 항복만 아니라 피로도 판정한다. 값과 근거를 함께 보인다.
- 식의 값이 손계산과 같다. 피로 강도가 공개된 실험값과 크게 다르지 않다.
- 피로 강도를 모르면 "기준을 만족합니다"라고 하지 않는다.

## 식

FKM 지침 (Analytical Strength Assessment)의 용접하지 않은 부품의 식이다.

- 백만 번을 견디는 응력의 크기: σ_W = f_W · R_m · K_R
- 표면의 영향: K_R = 1 − a_R · lg(Rz / µm) · lg(2 R_m / R_m,N,min). Rz가 1 µm보다 작으면 1이다.
- 횟수가 적으면 (N_D / N)^(1/5)배로 크다 (N_D는 백만 번). 1만 번보다 적으면 1만 번의 값을 쓴다.
- 알루미늄과 스테인리스강은 백만 번 뒤에도 1억 번까지 기울기 15로 준다.

| 재질 묶음 | f_W | a_R | R_m,N,min | 1억 번까지 줄어듦 |
|---|---|---|---|---|
| 압연한 강 | 0.45 | 0.22 | 400 MPa | 아니오 |
| 스테인리스강 | 0.40 | 0.22 | 400 MPa | 예 |
| 알루미늄 | 0.30 | 0.22 | 133 MPa | 예 |

지침의 원문은 사지 않았다. 표의 값은 지침을 옮긴 아래의 글에서 확인했다. 스테인리스강의 a_R과 R_m,N,min은 강의 값을 썼다 (지침에 따로 없음).

- McKelvey, Lee, Barkey (2012), <https://mbarkey.eng.ua.edu/courses/AEM649/McKelvey-Lee-Barkey-2012.pdf>: f_W, a_R, R_m,N,min, 기울기 15와 1억 번
- quadco, <https://www.quadco.engineering/en/know-how/material-fatigue-surface-roughness-factor.htm>: K_R의 식, 표면마다의 Rz (압연 200, 기계 가공 100, 연삭 12.5 µm)
- winLIFE FKM Quickcheck, <https://stz-verkehr.de/files/ftp/winlife/manual/de/winLIFE_FKM_QUICKCHECK.pdf>: 기울기 5와 15, 안전 계수 1.2~1.5
- Altair HyperLife 도움말: 강의 상수와 안전 계수 1.5

안전 기준은 항복과 같은 `criteria.safety_factor`다. 기본값 1.5는 지침에서 "고장의 결과가 크고 점검하지 않음"의 값이다.

## 구현한 것

- `packages/NuriOperations/src/fatigue.jl`: `fatigue_strength`, `strength_at`, `cycles_to_failure`, `judge_fatigue`.
- 재질 표에 인장 강도와 피로의 재질 묶음을 더했다. 티타늄은 지침에 없어서 묶음이 없다.
- 케이스의 새 키: `material.tensile_strength`, `material.fatigue_group`, `material.surface_roughness`, `material.fatigue_strength`, `criteria.shaking_time`. 답을 바꾸지 않으므로 고쳐도 다시 풀지 않는다.
- 앞에서 만든 케이스에 이름과 항복 강도만 있으면 재질 표의 값을 쓴다.
- 판정: 항복과 피로 가운데 하나라도 약하면 약한 것이다. 감쇠비가 가정한 값이면 절반일 때의 응력으로도 둘 다 견뎌야 한다.
- 화면: 조건의 "표면", 결과의 "흔드는 시간"과 피로의 여유, 안전 기준을 지키며 흔들 수 있는 시간.
- 함께 고친 것: 에이전트 서버 (`mcp.jl`)가 답을 쓰기 직전에 입력이 닫히면 그 답을 보내지 않고 끝나던 문제.

## 실험값과의 비교

매끈한 시편, 평균 응력 0. 계산은 시편의 잰 인장 강도로 했고 표면의 영향은 넣지 않았다.

| 재질 | 인장 강도 | 계산 (f_W · R_m) | 실험 | 차이 |
|---|---|---|---|---|
| S275JR+AR | 468.9 MPa | 211 MPa | 약 210 MPa (천만 번) | +0.5% |
| S355JR+AR | 512.8 MPa | 231 MPa | 약 240 MPa (2천만 번) | −4% |
| S355 (다른 논문) | 579 MPa | 261 MPa | 232 MPa (200만 번) | +12% |

- 출처: Gorash 외 (2025), <https://strathprints.strath.ac.uk/92334/>, Dantas 외, <https://eprints.whiterose.ac.uk/167455/>.
- 앞의 논문은 S355의 지침 값을 230 MPa로 적었다. 이 식의 값과 같다.
- 세 번째처럼 계산이 실험보다 클 수 있다. 안전 기준 1.5와 규격의 최소 인장 강도 (S355는 470 MPa)가 이 차이를 덮는다.
- 알루미늄과 스테인리스강은 실험값과 견주지 못했다.
- Eurocode 3 (EN 1993-1-9)의 용접하지 않은 판 (160급)은 끝없이 견디는 응력의 폭이 118 MPa, 크기로는 59 MPa다. 이 식의 S355 값 (압연한 표면, 안전 기준 1.5로 나누면 115 MPa)보다 두 배쯤 엄격하다. 건물과 다리는 Eurocode를 따라야 한다.

## 결과의 예

구멍 뚫린 S355 판, 고정한 면을 10 g로 흔듦, 789 Hz에서 최대 응력 65.6 MPa (오차 3%를 더해 67.5 MPa).

- 항복의 여유 5.26배, 피로의 여유 2.54배.
- 감쇠비를 가정해서, 절반이면 피로의 여유가 1.3배다. 앞에서는 "기준을 만족합니다"였지만 이제 잰 감쇠비를 달라고 한다.

## 한계

- 일정한 하중이 함께 있으면 판정하지 않는다. 지침의 식은 다음과 같다 (R ≤ 0): 견디는 응력이 1 / (1 + M · σ_m / σ_a)배로 준다. M = a_M · 10⁻³ · R_m / MPa + b_M이고, 강은 a_M = 0.35, b_M = −0.1, 알루미늄은 1.0, −0.04다. 출처: <https://www.einbock-akademie.de/mittelspannungsempfindlichkeit-fkm-richtlinie-dauerfestigkeit/>.
- 구멍처럼 응력이 빨리 줄어드는 자리가 더 견디는 효과 (지지 계수)는 넣지 않았다. 안전한 쪽이다.
- 용접, 부식, 비비는 자리, 100 °C가 넘는 온도, 진동수를 바꿔 가며 흔드는 시험의 누적 손상은 보지 않는다. 흔드는 시간 내내 응력이 가장 큰 진동수로 흔든다고 본다.
- 판정에서 뺀 자리 (고정한 면의 가장자리)의 피로는 보지 않는다.
- 에이전트 서버를 한 프로세스에서 2만 번 켜고 끄는 시험 가운데 Julia의 메모리 정리 (GC)에서 프로세스가 꺼졌다 (한 번은 오류를 확인했고, 한 번은 결과 없이 끝났다). 400번에서는 꺼지지 않았다. 원인은 찾지 못했다. 서버는 프로세스마다 한 번만 켜진다.

## 시험

- `packages/NuriOperations/test/result_view_tests.jl` ("피로 판정"), `mcp_tests.jl`
- `packages/NuriScreen/test/browser/shake_check.js`
