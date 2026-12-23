# 310r 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/spice_mos.jl`: 핵심 부품 `SpiceMOSCore` (Level 1·3 채널 전류는 이중수로
  미분, 벌크 접합 전류, 겹침·접합 전하), 용량 가지 `SpiceMOSCapacitor`, 합성 부품 `SpiceMOS` (rd, rs + 핵심), 생성자
  `SpiceNMOS`, `SpicePMOS`, 보조 함수 `spice_mos_channel_A`.
- `case_registry_310r.jl`: 케이스 파일 type `spice_nmos`, `spice_pmos`.
- `benchmarks/lib_electrical/spice_mos_fixtures.jl`, `bench_spice_mos.jl`: M1~M4, P1~P2.
- `packages/NuriNetwork/test/lib_electrical/spice_mos.jl`.

## 테스트 결과

단위 시험 56개 통과. 작업 폴더 전체 1367개, 정리 규칙 9783개 통과. 기준해 상대 오차: 정적 (M1, M2, P1) 4e-16, 전하 DOPRI5 1.4e-10 (M3, P2), BDF 5.7e-10~2.4e-9, M4 DOPRI5
6.8e-8 (벌크 전류 행).

## 명세와 다른 점

- 내재 게이트 용량 (Meyer, 전하 보존)은 아직 없다 (`intrinsic_capacitance=:none`만). 겹침·접합 전하는 있다.
- 온도는 열 전압 (벌크 접합, 약반전)에만 쓴다. 문서의 온도 의존 절 (KP, PHI, VBI, PB, IS, CJ의 온도식)은 읽지 못해
  매개변수를 온도로 바꾸지 않는다.
- NSUB, TOX에서 GAMMA, PHI, VTO, KP를 유도하는 선택지는 없다 (직접 준다). TOX는 Level 3의 COX에만 쓴다.
- 매개변수 단위는 SPICE 관례 (U0 cm²/(V s), NSUB cm⁻³, NFS cm⁻²)로 두고 안에서 SI로 바꾼다. 기본값은 SPICE3 값을
  썼다 (문서 매개변수 표를 읽지 못함).
- Level 3: NFS = 0이고 v_gs ≤ VTH이면 차단 (SPICE3과 같음). x_n의 Fn 항은 Fn V_b/(2 V_b)로 둔다 (문서 수식 글자가
  깨져 읽힘). Fs는 SPICE3 식 (XJ/L_eff 배율 포함)이다.
- 처음 조건을 끄면 용량 상태는 0 (마디 사이 전압 0)에서 시작한다.
- 잡음, 열 포트는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 용량 가지 (G–s, G–B, B–s 등)가 고리를 만든다 | 가지 전압을 상태로 두면 제약이 서로 의존 | 용량으로 이어진 마디 묶음마다 뿌리를 두고 상대 마디 전압을 상태로, 내부 미지수는 dv/dt | 해결 |
| M4 DOPRI5 오차 6.8e-8, DOPRI5 rtol 1e-12는 걸음 실패 | Level 3 영역 경계에서 미분이 끊김 | 한계를 따로 둠 (BDF는 2.4e-9) | 받아들임 |
| 매개변수 표, 온도 절을 못 읽음 | 문서가 길고 WebFetch가 요약함 | SPICE3 기본값, 온도는 열 전압만 | 결정 대기 |

## 질문

없음
