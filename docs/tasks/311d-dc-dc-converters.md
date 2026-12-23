# 311d Buck Converter, Boost Converter, Buck-Boost Converter

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Buck Converter | `BuckConverter` | 1+, 1−, 2+, 2− | 게이트 1개 (동기형 2개) |
| Boost Converter | `BoostConverter` | 1+, 1−, 2+, 2− | 게이트 1개 (동기형 2개) |
| Buck-Boost Converter | `BuckBoostConverter` | 1+, 1−, 2+, 2− | 게이트 1개 (4스위치형 4개) |

세 블록은 공통 합성 부품 `DCDCConverter`다 (`src/lib_electrical/dc_dc_converters.jl`).

## 식 출처

MathWorks 문서 (buckconverter, boostconverter, buckboostconverter). 문서는 매개변수 이름과 기본값만 글로 주고 회로는
그림으로만 보여 준다. 그래서 연결은 교과서 표준 회로로 둔다 (가정).

## 회로 (마디 a, b는 내부, 1−와 2−는 같은 마디)

- Buck 비동기: 스위치 1+ → a, 다이오드 1− → a, L a → 2+, C 2+ → 2−. 동기: S1 1+ → a, S2 a → 1−.
- Boost 비동기: L 1+ → a, 스위치 a → 1−, 다이오드 a → 2+, C. 동기: S1 a → 1−, S2 2+ → a.
- Buck-Boost 반전: 스위치 1+ → a, L a → 1−, 다이오드 2+ → a (출력 음수), C. 4스위치: S1 1+ → a, S2 a → 1−,
  L a → b, S3 b → 1−, S4 2+ → b.
- 스위칭 소자: 이상 스위치·MOSFET (G > V_th), IGBT (V_f), GTO·사이리스터 (V_gt, V_gt_off, I_hold) = `SwitchingDevice`.
- 다이오드: 동특성 없는 구간 선형 다이오드 (`PiecewiseLinearDiode`). `protection_diode`면 모든 스위치에 역병렬
  (비동기형 포함, 311g Simscape 비교로 확인).
- 선택 RC 스너버: 스위치마다 직렬 R·C.
- 기본값은 문서 값: R_on 1 mΩ, G_off 1e-5 S, V_th 6 V, V_f 0.8 V, L 1 µH, C 0.1 µF, ESR 1 µΩ, 스너버 0.1 Ω·0.1 µF.

## 없는 선택지

Averaged Switch (듀티 입력), 전기 게이트 포트 (G+, G−), 전하 동특성 다이오드 (역회복).

## 시험 모델 (`benchmarks/lib_electrical/dc_dc_converters_fixtures.jl`)

K1 Buck, K2 Boost (IGBT), K3 반전 Buck-Boost, K4 동기 Buck, K5 4스위치 Buck-Boost. 게이트 10 kHz 사인 + 치우침.

## 합격 기준

- 기준해 (연결표 구간 아핀 식 + 행렬 지수 + 다이오드 사건 이분법) 대비: DOPRI5 (최대 걸음 10 µs) 1.5e-10, BDF 1e-8.
- 케이스 파일 type `buck_converter`, `boost_converter`, `buck_boost_converter`.
