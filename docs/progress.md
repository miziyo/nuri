# 진행 기록

사용자 요청 (2026-12-14): "하면서 계속 어디까지 했는지 작성해 놓으라고". 검수 에이전트가 작업 단계가 바뀔 때마다 이 파일을 고친다. 최신 내용이 위에 온다.

## 지금 (2026-12-28, 1D 비교 갱신)

- 1D 블록: 1,095 / 1,096. 남은 1개는 `System-Level Refrigeration Cycle (2P)`다. 1,068개를 Simscape와 비교했고 43개가 아직 다르다 ([`accuracy.md`](accuracy.md)).
- 예제: Simscape 공식 예제 128개 가운데 117개와 Driveline 예제 76개 가운데 47개, OpenFOAM 튜토리얼 41개 가운데 37개, 구조 예제 64개, CAD 튜토리얼 115개가 맞는다.
- 지금 단계: 솔버를 거의 다 만들었다. 다른 툴보다 느리거나 덜 정확한 것을 고친다.
- 이어서 할 일: [`handoff.md`](handoff.md). 2026-12-19부터의 작업 기록은 `docs/reports/`와 [`handoff/finished-3d.md`](handoff/finished-3d.md)에 있다.

## 블록 완료 수 (재고표 `docs/simscape-inventory.csv` 기준)

| 라이브러리 | 완료 / 전체 | 비율 |
|---|---|---|
| Simscape Foundation | 294 / 294 | 100% |
| Simscape Driveline | 196 / 196 | 100% |
| Simscape Electrical | 286 / 286 | 100% |
| Simscape Fluids, Fluids (Hydraulics) | 303 / 304 | 99.7% |
| Simscape Battery | 16 / 16 | 100% |
| 합계 | 1,095 / 1,096 | 99.9% |

계획표 (끝난 일과 다음 순서): [`plan.md`](plan.md).

## 2026-12-18의 기록

- 작업: Simscape Foundation 294개를 모두 끝냈다 (060b Multibody Interface 2개가 마지막). 남은 1D 블록 769개는 라이브러리 작업 폴더 4개가 나눠 만든다 (`docs/lanes/`).
- 3D: 기반 (101), 기구 동역학 (060), 열전도 (102), 구조 (103), 유동 (104), 좌굴 (105)이 병합됐다.
- 직전 완료: 060b Rotational·Translational Multibody Interface 병합. 기준해와 rtol 1e-10에서 MI1 5.0e-9, MI2 1.7e-8 안. Simscape와 1.6e-8 안.
- 그 전: 059h Pipe (2P), 병진·회전 기계 변환기 (2P) 병합. 기준해와 rtol 1e-10에서 TP6 BDF 2.0e-8, TP7 BDF 5.6e-8. Simscape와 rtol 1e-10에서 6.6e-8 안.
- 그 전: 059g3 2상 유체 Pressure Source, Flow Rate Source 병합. 정적 기록 P3 (원천 가지 9개)는 Simscape와 6e-16. 기준해와 rtol 1e-10에서 TP4 BDF 5.4e-8, TP5 BDF 2.3e-9.
- 그 전: 059g2 2상 유체 물성 센서 4개 (포화, 열역학, 수송, 건도) 병합. 정적 기록 P2 (출력 138개)는 Simscape와 4e-15. TP3 기준해와 rtol 1e-10에서 BDF 4.8e-9, NDF 4.9e-9, DOPRI5 6.6e-8.
- 그 전: 059g1 2상 유체 분야 (IAPWS-IF97 물 표, 밀도 미분표)와 블록 10개 병합. 기준해와 rtol 1e-10에서 BDF 1.9e-9 (TP1 끓음), 3.3e-9 (TP2 응축). 정적 망 P1은 Simscape와 6e-13. Simscape 기록은 기준해와 1.1e-9, 7.6e-10 다르다.
- 그 전: 059e3b 체적실 S 포트, 체적실 습기 원천 모드 (없음, 상수, 입력), Moisture Source, Trace Gas Source 병합. MA5 기준해와 rtol 1e-10에서 BDF 1.0e-8, NDF 7.8e-9, DOPRI5 1.5e-7 (M = 0 꺾임, rtol과 함께 줄어듦). Simscape 기록은 기준해와 1.8e-10 다르다.
- 그 전: 059e3a 습공기 Pressure Source, Flow Rate Source, Moisture Separator 병합. Simscape 정적 기록 P3 (갈래 10개, 출력 104개)와 8.4e-15 안. MA4 기준해와 rtol 1e-10에서 5.2e-7 안 (가장 큰 오차는 분리기 W, rtol과 함께 줄어듦), Simscape와 5.2e-7. Simscape 기록은 기준해와 1.6e-9 다르다.
- 그 전: 059e2 습공기 센서 3개와 Measurement Selector 병합. MA3 기준해와 rtol 1e-10에서 1.9e-7 안.
- 그 전: 059e1 습공기 분야와 기본 블록 10개 병합. 기준해와 rtol 1e-10에서 MA1 3.2e-8, MA2 1.9e-7 안.
- 더 전: 059d Pipe (G)와 기계 변환기 2개 (G) 병합. 기준해와 rtol 1e-10에서 GP1 1.9e-9, GC1 4.3e-9 안 (rtol 1e-12에서 6.6e-11, 2.5e-11로 수렴). Simscape와 GP1 3.9e-9, GC1 9.4e-9. 압축성 없는 모드는 옵션 목록 ⑮.
- 더 전: 059c 기체 분야와 기본 블록 15개 (완전 기체) 병합. 기준해와 rtol 1e-10에서 G1 5.0e-8, G2 2.7e-7 안 (rtol 1e-12에서 1.5e-10, 5.8e-10으로 수렴). 기체 부품 야코비안은 새 자동 미분 수 `LocalDual`로 계산한다. 반완전·실제 기체는 옵션 목록 ⑮.
- 그보다 전: 059b Pipe (TL), 기계 변환기 2개 (TL), 059a 열액체 분야와 기본 블록 14개.
- 2026-12-17 사용자 결정 ("그래 그 방법이 맞겠다. 일단 만들고 최적화 하자"): 남은 1D 블록 769개를 라이브러리 작업 폴더 4개 (Driveline, Electrical+Battery, 유체 밸브, 유체 나머지)로 나눠 클라우드 스레드 4개가 동시에 만든다. 작업마다 바뀐 부분 시험 (`test/run_changed.jl`)만, 전체 시험은 하루 한 번, MATLAB은 PC에서 큐 (`benchmarks/matlab/run_queue.m`)로 몰아서. 규칙은 `docs/lanes/README.md`.
- 구현 담당: 검수 에이전트 (Codex는 2026-12-19 13:00에 돌아온다).

## 2026-12-18까지의 순서

1. (완료) 유체 묶음 7 (등온 액체 17개, 유압 23개). 사용자 승인 2026-12-14 "예, 시작".
   1. (완료) 058a 등온 액체 기본 망 12개: 액체 물성, Reservoir, Cap, 압력 원천, 유량 원천, 압력 센서, 유량 센서, Infinite Flow Resistance, Laminar Leakage, Flow Resistance, Local Restriction, Constant Volume Chamber.
   2. (완료) 058b Pipe (IL), Liquid Properties Sensor.
   3. (완료) 058c 등온 액체 기계 변환기 3개.
   4. (완료) 058d 유압 분야와 21개 (저항, 관, 체적실, 원천, 센서, H-IL 연결).
   5. (완료) 058e 종속 상태 검출 수정 (058d 검수에서 찾은 결함).
   6. (완료) 058f 유압-기계 변환기 2개.
2. (완료) 유체 묶음 8 (기체 18개, 열유체 17개, 습공기 22개, 2상 유체 19개, 모두 76개). 사용자 결정 2026-12-15: 76개 전부. 순서는 의존 관계로 검수 에이전트가 정했다.
   1. (완료) 059a 열액체 (TL) 분야와 기본 블록 14개: Thermal Liquid Settings, Absolute Reference, Reservoir, Cap, Infinite Flow Resistance, Flow Resistance, Local Restriction, Constant Volume Chamber, 원천 2개, 센서 4개. 이유: 등온 액체 (058a)에 에너지 (온도) 식만 더한다.
   2. (완료) 059b Pipe (TL), 기계 변환기 2개 (TL). 압축성 없는 모드는 옵션 목록 ⑭.
   3. (완료) 059c 기체 (G) 분야와 기본 블록 15개: Gas Properties, Absolute Reference, Reservoir, Cap, Infinite Flow Resistance, Flow Resistance, Local Restriction (막힘 흐름), Constant Volume Chamber, 원천 2개, 센서 5개 (Mach 포함). 이유: 059a의 에너지 식에 압축성 (완전 기체)을 더한다. 반완전·실제 기체는 옵션 목록 ⑮.
   4. (완료) 059d Pipe (G), 기계 변환기 2개 (G). 압축성 없는 모드는 옵션 목록 ⑮.
   5. (완료) 059e1 습공기 (MA) 분야와 기본 블록 10개: Moist Air Properties, Absolute Reference, Reservoir, Cap, Infinite Flow Resistance, Flow Resistance, Local Restriction, Constant Volume Chamber (응결), 센서 2개 (압력·온도, 유량). 미량 기체, 물방울은 옵션 목록 ⑯.
   5b. (완료) 059e2 습공기 센서 3개 (수분·미량 기체, 열역학 물성, 수송 물성)와 Measurement Selector.
   5c. (완료) 059e3a 습공기 Pressure Source, Flow Rate Source, Moisture Separator.
   5d. (완료) 059e3b 체적실 S 포트 (새 영역 T, x_w / Φ, ṁ_w, 습공기 매개변수 연결), 체적실 습기 원천 모드 (없음, 상수, 입력), Moisture Source, Trace Gas Source. 미량 기체 모델이 없으므로 Trace Gas Source는 효과가 없다 (ssc 식 그대로). 059e3을 나눈 이유: S 포트 영역과 매개변수 연결이 크다 (문제 기록 059e3a).
   6. (완료) 059f Pipe (MA), 기계 변환기 2개 (MA). 각도 입력 변환기의 dV/dt는 입력 미분이 아니라 축 각속도다 (Simscape 식).
   7. (완료) 059g 2상 유체 (2P) 분야와 기본 블록 16개 (059g1 10개, g2 물성 센서 4개, g3 원천 2개): Two-Phase Fluid Properties (압력-내부 에너지 표), 기본 요소, 원천 2개, 센서 6개 (포화 물성, 건도 포함). 이유: 물성 표와 상변화가 가장 어렵다. 앞 세 분야의 구조를 다시 쓴다.
   8. (완료) 059h Pipe (2P), 기계 변환기 2개 (2P).
   - 작업이 커지면 더 나눈다. 각 작업은 기존 절차 (독립 기준해, 같은 블록의 Simscape 모델, 문제 기록, 보고서)를 따른다.
3. Foundation 완료. 열린 질문: 사용자가 2026-12-15에 "그리고 나서 3D"라고 했다. 아래 Driveline 등 다른 라이브러리를 3D 뒤로 미루는지 묶음 8이 끝날 때 묻는다. 지금 계획은 그 뒤 Driveline, Electrical, Fluids, Battery 라이브러리.
4. ROADMAP 4~8단계 (2D 유한요소, 2D 유동, 연성, 3D, CAD).

## 2026-12-14의 예상 (기록)

- 지난 이틀 (12-13, 12-14)에 Foundation 블록 63개를 끝냈다 (113 → 176). 기존 분야를 쓰는 블록이었다.
- 유체는 새 분야 (압력, 질량 유량)와 물성 계산이 필요해서 더 느리다.

| 범위 | 남은 블록 | 예상 |
|---|---|---|
| 묶음 8 (기체, 열유체, 습공기, 2상) | 0 | 2026-12-18에 끝남 |
| Foundation 전체 | 0 | 2026-12-18에 끝남 |
| Simscape 1D 전체 | 769 | 여러 달 |
| ROADMAP 4~8단계 | — | 지금은 정하지 못함 |

예상은 수치 문제 (새 풀이 기능이 필요한 블록)가 나오면 늘어난다. 작업마다 이 표를 다시 계산한다.

## 끝난 작업 (2026-12-18까지)

| 작업 | 내용 | 병합 |
|---|---|---|
| 060b | Multibody Interface 2개 (3D 관절과 1D 회로망의 연결). Simscape Foundation 완료 | 2026-12-18 |
| 059h | Pipe (2P), 기계 변환기 2개 (2P). 유체 묶음 8 완료 | 2026-12-18 |
| 059b | Pipe (TL), 기계 변환기 2개 (TL). 희소 LU 피벗 검사를 열 최대값 기준으로 보강 | 2026-12-16 |
| 059a | 열액체 분야와 기본 블록 14개 (동반 온도 절점, IAPWS 물 표, 포트 대류) | 2026-12-16 |
| 058f | 유압-기계 변환기 2개 (병진, 회전; 압축성 있음·없음, 변위 계산·입력) | 2026-12-15 |
| 058e | 종속 상태 검출의 척도 수정 (최대곱 매칭 척도). 큰 저항 옆 이상 센서 회로가 R = 1e20까지 돎 | 2026-12-15 |
| 058d | 유압 분야와 블록 21개. 종속 상태 검출의 척도 결함 발견 (개선 목록 ⑩, 058e에서 수정) | 2026-12-15 |
| 058c | 등온 액체 기계 변환기 3개 (병진, 회전, IL-PB). 예제 희소·밀집 검사에서 BDF 걸음 선택 민감도 발견 (개선 목록 ⑨) | 2026-12-15 |
| 058b | Pipe (IL) 세 형태, Liquid Properties Sensor (IL) | 2026-12-15 |
| 058a | 등온 액체 분야와 기본 블록 12개 (Simulink 라이선스 오류로 반나절 지연) | 2026-12-14 |
| 057f | Cam and Follower (AB-PB), 일률 보존 부호, 시작 변위 두 번 풀기 | 2026-12-14 |
| 057e | Wheel and Axle (AB-PB) | 2026-12-14 |
| 057d | AB/PB 각도·길이 구동기 2개 | 2026-12-14 |
| 057c | AB/PB 마찰과 Hard Stop 7개 | 2026-12-14 |
| 057b | PB 병진 기본 블록 | 2026-12-14 |
| 057a | AB 회전 기본 블록 | 2026-12-14 |
| 056a, 056b | PS 조회 표 1D~4D, 산포 2D·3D | 2026-12-14 |
| 055a, 055b | Foundation 전기 블록 | 2026-12-13, 2026-12-14 |
