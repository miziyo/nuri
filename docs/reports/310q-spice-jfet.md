# 310q 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/spice_jfet.jl`: 핵심 부품 `SpiceJFETCore` (채널 전류, 게이트 접합 전류,
  접합 전하), 합성 부품 `SpiceJFET` (rd, rs + 핵심), 생성자 `SpiceNJFET`, `SpicePJFET`, 보조 함수
  `spice_jfet_channel_A`. 공핍 전하와 접합 전위 온도식은 310p 함수를 다시 쓴다.
- `case_registry_310q.jl`: 케이스 파일 type `spice_njfet`, `spice_pjfet`.
- `benchmarks/lib_electrical/spice_jfet_fixtures.jl`, `bench_spice_jfet.jl`: J1~J3, P1~P2.
- `packages/NuriNetwork/test/lib_electrical/spice_jfet.jl`.

## 테스트 결과

단위 시험 43개 통과. 기준해 상대 오차: J1·P1 7.9e-10 (게이트 전류가 GMIN 크기라 상대값이 큼), J2 3.2e-16, 전하 J3·P2 DOPRI5 3.7e-12, BDF 4.5e-10~7.6e-10. 작업 폴더 전체 1311개, 정리 규칙 9681개 통과.

## 명세와 다른 점

- 문서는 RD, RS의 연결을 그리지 않는다. SPICE처럼 바깥 D–안쪽 d, 바깥 S–안쪽 s 직렬 저항으로 둔다.
- 처음 조건을 끄면 접합 전압 상태 (v_gs, v_gd)는 0에서 시작한다. 켜면 v_gs = ICVGS, v_gd = ICVGS − ICVDS다.
- β(T) = β·T/TMEAS는 문서 식 그대로다 (SPICE3의 BETATCE 없음). 잡음, 열 포트는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| PJFET VTO 부호 | 처음에 P 채널 VTO를 양수로 봄 | PJFET 문서 확인: v_sg로 쓴 같은 식, 기본 −2 V | 해결 |
| 기준해 Newton 특이 야코비안 | 첫 추정값에서 큰 걸음이 차단 영역으로 감 | 모든 전압 걸음을 0.1 V로 제한 | 해결 |

## 질문

없음
