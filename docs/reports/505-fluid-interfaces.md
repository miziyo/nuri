# 505 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/fluid_interfaces.jl`: InterfaceTLIL, Interface2PTL, Interface2PG, InterfaceGMA, Interface2PMA.
- `packages/NuriNetwork/test/lib_fluid_systems/fluid_interfaces.jl`: 매개변수 검사, 야코비안, 정상 출력 (정방향·역방향) 시험.
- `benchmarks/lib_fluid_systems/fluid_interfaces_fixtures.jl`, `bench_fluid_interfaces.jl`: 시험 모델 I1–I5와 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_fluid_interfaces.m`: Simscape 기록 스크립트 (큐 `lib_fluid_systems.txt`).

## 테스트 결과

- 단위 시험: 48개 통과.
- 벤치마크 (풀이기 3종 × rtol 3개, 회로에 상태가 없어 모두 같은 값): I1 4.7e-7, I2 2.4e-10, I3 1.2e-14, I4 3.4e-11, I5 7.0e-10.
  한계는 측정값의 4배다.
- Simscape 비교 (PC R2026a, 국소 풀이기 0.01 s): I1 2.9e-11, I2 8.2e-14, I3 2.9e-11, I4 2.9e-11, I5 6.6e-14. 기준해 I1 4.7e-7은 기준해에 없는 TL 포트 열전도 항 때문이다 (Nuri와 Simscape는 맞음).

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 작은 역류 유량 (0.011 kg/s)에서 기준해와 T가 0.37 K 어긋남 (∝ 1/ṁ²) | 2P와 기체 포트 대류의 역류 문턱 유량이 커서 저장조와 절점의 전엔탈피가 섞임 | 기준해에 왼쪽 저장조 포트 대류 (Φ = (M + ṁ)/2 ht_L − (M − ṁ)/2 ht_l)를 넣음. 2P-G (I3)는 두 저장조 온도를 같게 둠 (기체 저항 양쪽 섞임) | 해결 |
| I1에 4.7e-7이 남음 | 기준해에 없는 열액체 포트 열전도 ((G/ṁ)²) | 한계에 반영 | 받아들임 |
| 습도 구조체의 바깥 생성자가 기본 생성자를 덮어써 미리 컴파일 실패 | 필드 수와 같은 위치 인자 바깥 생성자 | 검사 함수 `interface_humidity_spec`로 바꿈 | 해결 |

## 질문

없음.
