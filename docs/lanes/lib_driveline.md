# 작업 폴더 lib_driveline

범위: Simscape Driveline. 작업 번호 200–299. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 164 |
| 끝난 블록 | 37 |
| Simscape 비교 대기 | 200 (S1~S10), 201 (P1~P4), 202 (C1~C4), 202b (R1~R4), 203 (V1~V3), 204 (E1~E4). 매개변수 이름표는 PC 폴더 `local/ssc/lib_driveline_block_parameters.csv`에 있다 (2026-12-18, 3,576줄). 변속기 7종 구조표는 `local/ssc/lib_driveline_transmissions/` (하위 블록 915개, 연결 1,293줄) |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 200 스프링·감쇠기 10개 (선형·비선형·가변, 회전·병진)와 Torsional Spring-Damper: 같은 힘 식에 특성 함수만 다르다.
- 201 원천 8개 (사인, 잡음)와 일률 센서 2개.
- 201b 관성·하중 3개 (가변 관성, 가변 질량, 불균형 하중). Battery (System-Level)는 전기 식이라 따로 한다.
- 202 연결·구동 13개 (Torsional Spring-Damper는 200으로 옮김. 벨트, 체인, 케이블, 로프 드럼, 유연 축, 유니버설 조인트, 토크 컨버터 등).
- 203 타이어·차량 9개 (Magic Formula 공통식 먼저).
- 204 엔진·모터 13개 (Generic Engine, 프로펠러, 피스톤 엔진 부품).
- 205 기어 2개 (Limited-Slip Differential, Transmission).
- 206~ 변속기 7종 (102줄). 이미 있는 클러치·유성 기어·관성 블록을 짜 맞춘 예제 모델의 하위 블록이다. 변속기 하나를 작업 하나로 한다.

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| Simscape Driveline | Couplings & Drives | - | 14 |
| Simscape Driveline | Couplings & Drives | Springs & Dampers | 10 |
| Simscape Driveline | Engines & Motors | - | 8 |
| Simscape Driveline | Engines & Motors | Engine Subcomponents | 5 |
| Simscape Driveline | Gears | - | 2 |
| Simscape Driveline | Inertias & Loads | - | 3 |
| Simscape Driveline | Sensors | - | 2 |
| Simscape Driveline | Sources | - | 9 |
| Simscape Driveline | Tires & Vehicles | - | 7 |
| Simscape Driveline | Tires & Vehicles | Tire Subcomponents | 2 |
| Simscape Driveline | Transmissions | 10-Speed | 14 |
| Simscape Driveline | Transmissions | 4-Speed CR-CR | 13 |
| Simscape Driveline | Transmissions | 4-Speed Ravigneaux | 12 |
| Simscape Driveline | Transmissions | 6-Speed Lepelletier | 16 |
| Simscape Driveline | Transmissions | 7-Speed Lepelletier | 18 |
| Simscape Driveline | Transmissions | 8-Speed | 12 |
| Simscape Driveline | Transmissions | 9-Speed | 17 |

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
| 200 스프링·감쇠기 | 11 (Rotational/Translational Damper는 Foundation 부품과 같은 식) | #11 | 대기 |
| 201 원천·일률 센서 | 10 | #11 | 대기 (사인 원천만) |
| 202 연결 (가변비 변속, 유니버설 조인트, 토크 컨버터, 유연 축) | 4 | #14 | 대기 |
| 202b 케이블, 로프 드럼, 공기 스프링, 충격 흡수기 | 4 | #15 | 대기 |
| 203 차체, Magic Formula 타이어 2종, 단순 타이어 | 4 | #16 | 대기 |
| 204 일반 엔진, 공기·선박 프로펠러, 풍력 터빈 | 4 | #17 | 대기 |
