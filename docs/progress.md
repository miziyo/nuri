# 진행 기록

사용자 요청 (2026-12-14): "하면서 계속 어디까지 했는지 작성해 놓으라고". 검수 에이전트가 작업 단계가 바뀔 때마다 이 파일을 고친다. 최신 내용이 위에 온다.

## 지금 (2026-12-14)

- 작업: 058c 등온 액체 기계 변환기 3개 (Translational, Rotational, Translational IL-PB).
- 단계: Simscape 식 조사 끝. 구현을 시작한다.
- 직전 완료: 058b Pipe (IL), Liquid Properties Sensor (IL) 병합 (기준해와 Simscape 모두 5.4e-9 안).
- 구현 담당: 검수 에이전트 (Codex는 2026-12-19 13:00에 돌아온다).

## 블록 완료 수 (재고표 `docs/simscape-inventory.csv` 기준)

| 라이브러리 | 완료 / 전체 | 비율 |
|---|---|---|
| Simscape Foundation | 190 / 294 | 64.6% |
| Simscape Driveline | 32 / 196 | 16.3% |
| Simscape Electrical | 1 / 286 | 0.3% |
| Simscape Fluids, Fluids (Hydraulics), Battery | 0 / 320 | 0% |
| 합계 | 223 / 1,096 | 20.3% |

## 남은 순서

1. 유체 묶음 7 (등온 액체 17개, 유압 23개). 사용자 승인 2026-12-14 "예, 시작".
   1. (완료) 058a 등온 액체 기본 망 12개: 액체 물성, Reservoir, Cap, 압력 원천, 유량 원천, 압력 센서, 유량 센서, Infinite Flow Resistance, Laminar Leakage, Flow Resistance, Local Restriction, Constant Volume Chamber.
   2. (완료) 058b Pipe (IL), Liquid Properties Sensor.
   3. 058c 등온 액체 기계 변환기 3개.
   4. 058d 유압 23개.
2. 유체 묶음 8 (기체 18개, 열유체 17개, 습공기 22개, 2상 유체 19개). 시작 전에 사용자에게 범위를 묻는다.
3. Foundation 완료. 그 뒤 Driveline, Electrical, Fluids, Battery 라이브러리.
4. ROADMAP 4~8단계 (2D 유한요소, 2D 유동, 연성, 3D, CAD).

## 예상 (2026-12-14 기준, 지난 이틀의 속도로 셈)

- 지난 이틀 (12-13, 12-14)에 Foundation 블록 63개를 끝냈다 (113 → 176). 기존 분야를 쓰는 블록이었다.
- 유체는 새 분야 (압력, 질량 유량)와 물성 계산이 필요해서 더 느리다.

| 범위 | 남은 블록 | 예상 |
|---|---|---|
| 묶음 7 (등온 액체, 유압) | 26 | 3~4일 |
| 묶음 8 (기체, 열유체, 습공기, 2상) | 76 | 2~3주 (물성 표, 질량·에너지 보존) |
| Foundation 전체 | 104 (Multibody 인터페이스 2개 제외 102) | 2027년 1월 초 |
| Simscape 1D 전체 | 873 | 여러 달 |
| ROADMAP 4~8단계 | — | 지금은 정하지 못함 |

예상은 수치 문제 (새 풀이 기능이 필요한 블록)가 나오면 늘어난다. 작업마다 이 표를 다시 계산한다.

## 끝난 작업 (최근)

| 작업 | 내용 | 병합 |
|---|---|---|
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
