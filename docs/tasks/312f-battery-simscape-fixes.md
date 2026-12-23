# 312f: 배터리·냉각판을 Simscape 기록에 맞추기

## 범위
정확도 점검 스레드가 찾은 배터리 차이 3가지 (docs/problems/172-pc-battery-comparison.md)를 고친다. 불합격이던 4개 CSV
(energy_sources_B1, cooling_plates_Q1~Q3)를 함께 넣는다. 나머지 20개 CSV와 스크립트는 이미 main에 있다.

## 고친 식과 선택지
| 번호 | 블록 | 기본 (Simscape) | 예전 방식 선택지 |
|---|---|---|---|
| 1 | Battery (`EEBattery`) | 자가 방전 저항 R₂는 내부 전원 양단: 단자 식에 없고, 유한 용량이면 dq/dt = −i − V_oc/R₂ | `self_discharge_location=:terminals` |
| 2 | 냉각판 3종 | 관의 동적 압축성은 공통 `PipeTL`에서 끌 수 없다. t = 0의 dP만 다르고 0.5 s부터 같다. 비교에서 t = 0 기록을 뺀다 | 없음 (공통 PipeTL에 압축성 끄기가 생기면 다시 본다) |
| 3 | 냉각판 (두 면) | 판 온도 출력은 두 시트의 평균 n_x n_y개 (새 부품 `EEMeanTemperatureSensor`) | `sheet_temperatures=:each` |
