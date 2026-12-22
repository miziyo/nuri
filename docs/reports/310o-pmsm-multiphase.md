# 310o 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/pmsm_multiphase.jl`: 공통 다상 부품 `EEMultiphasePMSM`과 생성자
  `PMSMFivePhase`, `PMSMFourPhase`, `PMSMSixPhase`, `PMLSM`, 부품 `PMSMDQ0`, `PMSMSinglePhase`,
  보조 함수 `multiphase_dq_inductances`, `multiphase_phase_currents`.
- `case_registry_310o.jl`: 케이스 파일 type `pmsm_five_phase`, `pmsm_four_phase`, `pmsm_six_phase`, `pmlsm`,
  `pmsm_dq0`, `pmsm_single_phase`.
- `benchmarks/lib_electrical/pmsm_multiphase_fixtures.jl`, `bench_pmsm_multiphase.jl`: F1~F6, D1, S1.
- `packages/NuriNetwork/test/lib_electrical/pmsm_multiphase.jl`.

## 테스트 결과

단위 시험 55개 통과. 기준해 상대 오차: DOPRI5 5.4e-12~2.2e-10, BDF 6.2e-10~4.4e-9.
기준해는 문서 변환 행렬을 행 그대로 만들고 역행렬을 수치로 구한 식이라, 변환·결선·회로망 연결을 따로 검증한다.
PMLSM은 3상 PMSM과 rtol 1e-8로 같다.

## 명세와 다른 점

- 회전자 각 오프셋: 4상·5상 문서는 d축 정의에 π/2를 쓴다 (행 꼴이 다름). Nuri는 모든 기계에서 θ_r = 0일 때 a상
  자속이 최대가 되게 둔다 (5상은 문서 행과 같은 결과, 4상은 문서 표기와 π/2 차이일 수 있음, Simscape 비교로 확인).
- 5상 xy 짝은 문서대로 θ_e로 도는 행에 속도 항 없이 L_x = L_d, L_y = L_q다 (물리 유도와 다름, 문서 식을 따름).
- 6상 z1·z2 행은 문서 추출이 깨져 dq·두 영상 벡터에 직교하는 고정 행 cos 5α, −sin 5α로 둔다. 인덕턴스가 모두
  L_0이고 결합이 없어 상 전류는 기저와 무관하다.
- 4상 사각 결선은 a: a–b, b: b–c, c: c–d, d: d–a로 가정한다. 십자 결선은 별 결선으로 본다.
- DQ0 포트 전류는 i_d, i_q, i_0로 가정한다 (문서에 없음). 포트 전력은 기계 전력의 2/3다.
- 단상 "정지 회전자 위치" θ_s는 전기각 오프셋으로 가정한다.
- 표 (Tabulated) 선택지, 철손, 열 포트, 합성 포트는 없다.

## 겪은 문제

없음

## 질문

없음
