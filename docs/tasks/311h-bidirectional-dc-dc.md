# 311h Bidirectional DC-DC Converter

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Bidirectional DC-DC Converter | `BidirectionalDCDCConverter` | 1+, 1−, 2+, 2− | 게이트 2개 (비절연형), 8개 (이중 능동 브리지) |

311d의 공통 합성 부품 `DCDCConverter`다 (`src/lib_electrical/bidirectional_dc_dc.jl`).

## 식 출처

MathWorks 문서 (bidirectionaldcdcconverter). 문서는 비절연형 (스위치 2개), 절연형 (6개, 고주파 변압기), 이중 능동
브리지 (8개)와 매개변수 기본값만 글로 준다. 회로는 그림뿐이라 표준 회로로 가정한다.

## 회로 (가정)

- C1: 1+ → 1−, C2: 2+ → 2− (ESR 포함).
- 비절연형: S1 1+ → a, S2 a → 1−, L a → 2+ (직렬 R), 1−와 2−는 같은 마디. 1쪽이 고전압 쪽.
- 이중 능동 브리지: 1쪽 브리지 S1~S4, 변압기 (`MutualInductor`) 1차 a → b, 2차 d → c, 2쪽 브리지 S5~S8. 두 쪽은 떨어져
  있다. 직렬 L과 R_l은 1차 권선과 직렬이다 (311m에서 PC Simscape로 확인해 고침: 처음에는 2차 c → d, 직렬 L 없음).
  직렬 L은 상태를 늘리지 않게 1차 자기 인덕턴스에 더하고 M은 그대로 둔다.
- 보호 다이오드 기본 있음, 스위칭 소자 5종, RC 스너버.

## 없는 선택지

절연형 (6스위치, 회로를 알 수 없음), 등가 PWM 모델, Averaged Switch, 전하 동특성 다이오드.

## 시험 모델 (`benchmarks/lib_electrical/bidirectional_dc_dc_fixtures.jl`)

B1 비절연형 강압 (1 → 2), B2 비절연형 승압 (2 → 1), B3 이중 능동 브리지 (위상 차 0.6 rad).

## 합격 기준

- 기준해 (311f 엔진 + 변압기 상태) 대비: DOPRI5 (최대 걸음 10 µs) 6e-11, BDF 5.5e-9.
- 케이스 파일 type `bidirectional_dc_dc_converter`.
