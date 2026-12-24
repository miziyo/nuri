# 313e 보고서: Environment Parameters (SPICE 회로의 온도와 GMIN)

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/environment_parameters.jl` (새 파일):
  - `EnvironmentParameters(; temperature_K=300.15, minimum_conductance_S=1e-12)`: 전기 포트 하나, 전류 0.
    같은 전기 연결 묶음의 SPICE 부품에 회로 온도 T와 GMIN을 준다. 식은 PC 측정 `docs/problems/313c-pc-probe.md` 7절.
  - 공통 영역 매개변수 틀 (`resolve_domain_parameters`, `NetworkBlock`을 만들 때 한 번 부름)에 전기 분야 메서드를
    더했다: `has_domain_parameters(::Type{Electrical}) = true`, `default_domain_parameters(::Type{Electrical}) = nothing`
    (블록이 없는 묶음은 부품을 그대로 쓴다), `domain_parameter_source(::EnvironmentParameters)`, 그리고 SPICE 부품마다
    `with_domain_parameters`. 한 묶음에 블록이 둘이면 공통 틀이 ArgumentError를 낸다 (Simscape 컴파일 오류와 같음).
  - 받는 부품: `SpiceDiode` (`circuit_temperature_K`, `GMIN`), `SpiceNMOS`·`SpicePMOS`의 코어 `SpiceMOSCore`
    (같음), `SpiceResistor` (`temperature_K`), `SpiceDCCurrentSource(; minimum_conductance=true)` (`GMIN`).
    부품은 사용자가 준 키워드를 저장해 두고, 환경이 있으면 그 키워드에 환경 값을 더해 생성자로 다시 만든다.
    같은 키워드를 사용자가 직접 주었으면 어느 쪽을 쓸지 모르므로 ArgumentError다.
- 기존 SPICE 부품 (lib_electrical 안, 환경 블록이 없을 때 결과는 그대로):
  - `diodes.jl` `SpiceDiode`, `spice_mos.jl` `SpiceMOSCore`: 마지막 필드 `keywords` (사용자 키워드)를 더했다.
    키워드 생성자는 `SpiceDiode(; keywords...) = spice_diode(values(keywords); keywords...)` 꼴이다 (본체는 그대로).
  - `spice_mos.jl`: SPICE3 온도 보정과 `TMEAS=300.15` 키워드를 더했다 (측정 7절): KP(T) = KP (T/T_m)^−1.5 (U0도),
    IS(T) = IS exp(−E_g(T)/V_t(T) + E_g(T_m)/V_t(T_m)) (JS도), φ(T) = (T/T_m)(PHI − pb(T_m)) + pb(T),
    VBI(T) = VTO − GAMMA √PHI + p (E_g(T_m) − E_g(T))/2 + (φ(T) − PHI)/2, 채널 식의 PHI 자리에 φ(T).
    T = T_m이면 보정 블록을 건너뛰어 예전 값과 비트까지 같다.
  - `relays.jl` `SpiceResistor`: Foundation `Resistor`를 돌려주던 함수를 같은 식의 lane 부품 (필드 `resistance_Ohm`,
    `keywords`)으로 바꿨다. 다른 타입이라야 환경을 받을 수 있다.
  - `waveform_sources.jl` `SpiceDCCurrentSource`: 키워드 `minimum_conductance=false`, `GMIN=1e-12`를 더했다. 기본 (false)은
    예전처럼 `WaveformCurrentSource`를 돌려주고, true면 GMIN 병렬 `SpiceDCCurrentSourceGMIN`을 돌려준다.
- 케이스 키: `environment_parameters` (`Temperature`, `GMIN`, `case_registry_313e.jl`).
- 시험 회로 `benchmarks/lib_electrical/environment_fixtures.jl`, 벤치마크 `bench_environment_parameters.jl` (6사례).
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/environment_parameters.jl`: 매개변수, 부품 다시 만들기 (다이오드
  IS(T), 고정 온도, 저항, 전류원), NMOS 온도 식과 350 K 코어의 자동 미분 = 중심 차분, 회로 묶음 (GMIN이 전압을 바꿈,
  블록 둘 오류, 키워드 충돌 오류), Simscape 3사례, 케이스 키.

### 방법을 고른 이유
조사한 두 방법 가운데 (a)에 가까운 방법을 골랐다. lane 문서는 "공통 domain_parameters 변경이 필요하다"고 적었지만,
공통 틀은 이미 분야별 일반 함수 (`has_domain_parameters`, `default_domain_parameters`, `domain_parameter_source`,
`with_domain_parameters`)로 열려 있다. 그래서 lib_electrical 파일에 전기 분야 메서드만 더하면 되고 공통 파일은 바꾸지
않는다. 이 틀은 `NetworkBlock`을 만들 때 묶음을 찾고 부품을 바꿔 넣으므로 Julia 코드와 케이스 파일 (블록을 부품
하나로 등록) 모두 따로 할 일이 없다. (b) `environment=` 키워드는 사용자가 묶음을 직접 찾아 모든 SPICE 부품에 넘겨야 하고,
케이스 파일에는 등록 함수 밖에서 블록을 찾아 넘기는 공통 코드가 필요해서 버렸다.
블록이 없는 묶음은 `nothing`을 받아 부품을 그대로 둔다. 그래서 환경 블록이 없는 회로망의 부품 매개변수는 예전과 같다.
더해진 일은 회로망을 만들 때 전기 포트를 묶는 union-find 한 번이다.

## 테스트 결과
Simscape 기록 (BDF rtol 1e-10). 전압은 최대 차이, 소자 전류는 점마다 |Nuri − 기록|/|기록|의 최댓값.
한계: 전압 1e-12 V, 전류 1e-9 (Simscape 기록 rtol 1e-9, PC 검산 4.3e-11).

| 사례 | 환경 | 전압 [V] | 전류 (상대) |
|---|---|---|---|
| en_diode | 없음 | 8.9e-16 | 2.8e-11 |
| en_diode_hot | 350 K | 8.9e-16 | 4.3e-11 |
| en_diode_gmin | GMIN 1e-6 S | 8.9e-16 | 1.2e-11 |
| en_nmos | 없음 | 8.9e-16 | 4.9e-12 |
| en_nmos_hot | 350 K, GMIN 1e-6 S | 8.9e-16 | 4.3e-12 |
| en_resistor_hot | 350 K | 8.9e-16 | 4.6e-12 |

- 단위 시험 49개 통과 (`environment_parameters.jl`). 벤치마크 12개 통과.
- 바꾼 부품의 기존 시험·벤치마크도 통과: 단위 시험 `diodes.jl` 29, `spice_mos.jl` 56, `switches.jl` 83,
  `bench_diodes`, `bench_spice_mos`, `bench_sources`, `bench_energy_sources`, `bench_polynomial_sources`, `bench_servo`.
- 정리 규칙 시험 16918개 통과.
- en_nmos_hot의 5.6 V 전류는 환경 없음보다 16 % 작다. 이전 NMOS (온도는 열 전압에만)로는 맞출 수 없었다.

## 명세와 다른 점
- **SPICE DC Current Source의 GMIN 병렬**: Simscape 기본은 켜짐이다. Nuri 기본은 예전처럼 꺼짐 (`minimum_conductance=false`)으로
  두었다 (환경 블록이 없을 때 기본 동작을 바꾸지 않는다는 제약). 켜면 환경의 GMIN을 받는다. 이 블록은 측정 기록이 없다.
- **N-Channel MOSFET (일반 블록)**: 측정 7절에서 350 K, GMIN 1e-6 S를 주면 드레인 전류가 최대 2 µA 달라졌다. 온도와 GMIN
  중 무엇 때문인지 나누지 않았으므로 구현하지 않았다. 일반 Diode, NPN은 변화가 없다 (기본 설정).
- **환경을 받지 않는 SPICE 부품**: NPN·PNP (`spice_bjt.jl`), NJFET·PJFET (`spice_jfet.jl`), NIGBT, SPICE 스위치와 다른 전원.
  키워드 `circuit_temperature_K`, `GMIN`은 있지만 측정하지 않았다 (측정 10절). BJT는 Thyristor 합성 부품 안에서도 쓰이므로
  재기 전에 붙이면 Thyristor가 바뀐다.
- **PMOS 온도 보정**: SPICE3처럼 E_g 항에 극성 부호 p를 곱했다 (측정은 NMOS만). Level 3의 U0 보정도 SPICE3를 따랐고 측정은 Level 1만이다.
  GAMMA ≠ 0의 VBI 식은 SPICE3 식이다 (측정은 GAMMA = 0에서 확인).
- 접합 용량의 온도 의존 (PB, CJ)은 넣지 않았다 (측정 없음).
- **묶음 규칙**: 공통 틀을 따라 ground는 한 절점이고 한 부품의 전기 포트는 모두 한 묶음이다. 그래서 ground를 쓰는 두 회로는
  한 묶음이고 블록을 둘 달면 오류다. Simscape에서 서로 다른 Electrical Reference로 나뉜 회로의 전파는 재지 않았다.
- 케이스 파일의 기존 등록 (`spice_nmos`, `spice_dc_current_source`)에는 새 키워드 (`TMEAS`, `minimum_conductance`)를 넣지
  않았다 (다른 작업의 등록 파일). Julia 생성자에서는 쓸 수 있다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 접어 넣은 SPICE 부품을 다른 온도로 다시 계산할 수 없음 | 생성자가 온도를 상수로 접고 원래 값을 버린다 | 사용자 키워드를 필드에 저장하고 생성자로 다시 만든다 | 해결 |
| `SpiceResistor`, `SpiceDCCurrentSource`가 공통 타입을 돌려줌 | 공통 `Resistor`에 메서드를 달면 모든 저항이 바뀐다 | lane 타입 `SpiceResistor`, `SpiceDCCurrentSourceGMIN` | 해결 |
| NMOS 350 K 전류가 맞지 않음 (이전 모델) | 온도를 열 전압에만 썼다 | 측정 7절의 SPICE3 보정 (KP, IS, φ, VBI) | 해결 |
| 블록이 없는 묶음에서 사용자 온도 키워드를 덮어쓸 위험 | 기본 영역 값을 넘기면 구분할 수 없다 | 기본값을 `nothing`으로 두고 그대로 쓴다 | 해결 |
| NMOS는 합성 부품이라 바깥 부품에 메서드를 달면 쓰이지 않음 | 회로망에 펼쳐 넣는 것은 코어 | `SpiceMOSCore`에 메서드 (RD, RS는 온도와 무관) | 해결 |
| 합친 뒤 NuriDiagram 시험 "기본값을 모두 적은 케이스가 적지 않은 케이스와 같은 블록을 만든다"가 spice_diode·spice_nmos·spice_pmos·spice_resistor에서 실패 | 부품이 사용자가 준 키워드만 NamedTuple로 담아, 기본값을 적은 케이스와 안 적은 케이스의 값이 달랐다 | 기본값까지 모두 담은 `Dict{Symbol, Any}` (`ee_resolved_keywords`)로 바꿈. 환경 블록이 있으면 Diode·MOS·Resistor의 T·GMIN 키워드는 블록 값이 대신한다 (DC Current Source의 GMIN 충돌 오류는 그대로) | 해결 |

## 질문
- 공통 파일 변경 없이 구현했다. lane 문서의 "공통 domain_parameters가 필요하다"는 줄은 고치지 않았다 (고칠 수 없는 파일).
- 고칠 수 있는 파일 목록 밖의 기존 lib_electrical 파일 네 개 (`diodes.jl`, `spice_mos.jl`, `relays.jl`, `waveform_sources.jl`)를
  위처럼 고쳤다. 환경 값을 받으려면 꼭 필요했다. 다른 갈래와 겹치지 않는 파일이다.
- SPICE DC Current Source의 GMIN 병렬 기본값을 Simscape처럼 켜짐으로 바꿀까? (이전 기록과의 차이는 1e-12 S × 전압이다.)
