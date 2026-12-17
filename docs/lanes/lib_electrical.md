# 작업 폴더 lib_electrical

범위: Simscape Electrical, 그 뒤 Simscape Battery. 작업 번호 300–399. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 301 |
| 끝난 블록 | 0 |
| Simscape 비교 대기 | 없음 |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 300 수동 소자 기본 (Capacitor, Inductor, 가변·비선형 소자, 부하). Foundation 전기 소자 식을 다시 쓴다.
- 301 원천 (DC, 구간 선형, 펄스, 3상 원천)과 SPICE 원천 20개 (같은 파형 식을 묶는다).
- 302 스위치·차단기·계전기 13개.
- 303 센서·변환기 24개.
- 304 반도체 기본 (다이오드, MOSFET, IGBT, BJT, JFET)과 SPICE 반도체 8개.
- 305 집적 회로와 논리 21개.
- 306 변압기·선로 18개, 3상 연결 (Connectors & References 14개).
- 307 변환기 27개 (평균값 모델 먼저).
- 308~ 전기 기계 56개 (직류 전동기 → 유도기 → 동기기·PMSM → 스테퍼·릴럭턴스 → 압전·솔레노이드). dq 변환 공통 코드를 먼저 만든다.
- 끝: Simscape Battery 16개.

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| Simscape Electrical | Additional Components | SPICE Passives | 3 |
| Simscape Electrical | Additional Components | SPICE Semiconductors | 8 |
| Simscape Electrical | Additional Components | SPICE Sources | 20 |
| Simscape Electrical | Connectors & References | - | 14 |
| Simscape Electrical | Electromechanical | Asynchronous | 7 |
| Simscape Electrical | Electromechanical | Brushed Motors | 5 |
| Simscape Electrical | Electromechanical | - | 5 |
| Simscape Electrical | Electromechanical | Mechanical | 2 |
| Simscape Electrical | Electromechanical | Mechatronic Actuators | 9 |
| Simscape Electrical | Electromechanical | Permanent Magnet | 10 |
| Simscape Electrical | Electromechanical | Reluctance & Stepper | 7 |
| Simscape Electrical | Electromechanical | Synchronous | 11 |
| Simscape Electrical | Integrated Circuits | - | 10 |
| Simscape Electrical | Integrated Circuits | Logic | 11 |
| Simscape Electrical | Passive | - | 24 |
| Simscape Electrical | Passive | Lines | 7 |
| Simscape Electrical | Passive | RLC Assemblies | 6 |
| Simscape Electrical | Passive | Thermal | 4 |
| Simscape Electrical | Passive | Transformers | 11 |
| Simscape Electrical | Semiconductors & Converters | Converters | 27 |
| Simscape Electrical | Semiconductors & Converters | - | 23 |
| Simscape Electrical | Semiconductors & Converters | Semiconductor Switch Selector | 1 |
| Simscape Electrical | Sensors & Transducers | - | 24 |
| Simscape Electrical | Sources | - | 20 |
| Simscape Electrical | Switches & Breakers | - | 11 |
| Simscape Electrical | Switches & Breakers | Relays | 2 |
| Simscape Electrical | Utilities | - | 3 |
| Simscape Battery | Cells | - | 4 |
| Simscape Battery | Cells | Electrochemical | 1 |
| Simscape Battery | Connectors | - | 1 |
| Simscape Battery | Cyclers | - | 3 |
| Simscape Battery | HIL | - | 3 |
| Simscape Battery | Thermal | - | 4 |

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
