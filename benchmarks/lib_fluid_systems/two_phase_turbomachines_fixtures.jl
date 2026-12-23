# 작업 510c 2상 터보 기계의 시험 모델 K1 (압축기), K2 (용적형 압축기), K3 (터빈)이다. 모두 과열 수증기를 쓴다.
# 회로: 물성 블록 (물) n0, 저장조 n0 → 유량 센서 → a → 기계 (A = a, B = b) → b → 국부 조임 (고정 면적) → 저장조 out.
# b에 체적실 (1e-3 m³, 포트 1개)이 있다. 모든 포트 면적 0.01 m². 축: 각속도 원천 ω(t) = 바탕 + 진폭 sin(2πt)가 s를 돌리고,
# 토크 센서 s → r, 기계 R = r, C = 바닥이다. 기계 매개변수는 블록 기본값이다.
# 모델마다 (입구 압력 Pa, 입구 온도 K, 출구 압력 Pa, 출구 온도 K, 조임 면적 m², ω 진폭, ω 바탕 rad/s,
# 체적실 시작 압력 Pa, 체적실 시작 온도 K)는 TWO_PHASE_TURBOMACHINES_CASES에 있다.
# 출력: ṁ (n0 → a) [kg/s], Φ (n0 → a) [W], τ (s → r) [N·m], p_a [Pa], u_a [J/kg], p_b [Pa], T_b [K], u_b [J/kg].
# 기준해: 같은 회로 BDF rtol 1e-12. 기계 식 자체는 단위 시험에서 PC Simscape 탐침 점 (benchmarks/data/probe_510_*.csv)과
# 따로 대조한다.
module TwoPhaseTurbomachinesFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

export TWO_PHASE_TURBOMACHINES_MODELS, TWO_PHASE_TURBOMACHINES_CASES, TWO_PHASE_TURBOMACHINES_STEPS,
    TWO_PHASE_TURBOMACHINES_END_S, TWO_PHASE_TURBOMACHINES_REFERENCE_LIMITS, TWO_PHASE_TURBOMACHINES_SIMSCAPE_LIMITS,
    build_two_phase_turbomachines_network, build_two_phase_turbomachines_system, two_phase_turbomachines_reference,
    two_phase_turbomachines_simscape, two_phase_turbomachines_relative_error

const TWO_PHASE_TURBOMACHINES_MODELS = ("K1", "K2", "K3")
const TWO_PHASE_TURBOMACHINES_STEPS = 100
const TWO_PHASE_TURBOMACHINES_END_S = 1.0
const PORT_AREA_M2 = 0.01
const CHAMBER_VOLUME_M3 = 1e-3
const TWO_PHASE_TURBOMACHINES_CASES = (
    K1=(inlet_Pa=2e5, inlet_K=450.0, outlet_Pa=2e5, outlet_K=450.0, restriction_m2=6e-4, amplitude=100.0,
        bias=2500.0, chamber_Pa=2.8e5, chamber_K=490.0),
    K2=(inlet_Pa=1e6, inlet_K=520.0, outlet_Pa=1e6, outlet_K=520.0, restriction_m2=5e-6, amplitude=60.0,
        bias=150.0, chamber_Pa=2e6, chamber_K=600.0),
    K3=(inlet_Pa=4e5, inlet_K=500.0, outlet_Pa=1e5, outlet_K=450.0, restriction_m2=6e-3, amplitude=100.0,
        bias=300.0, chamber_Pa=1.37e5, chamber_K=406.0))

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 측정값 (2026-12-23, 블록 안 입구 상태와 압축기 지도·효율 꼴을 Simscape에 맞춘 뒤)의 4배를 유효숫자 한 자리로 올림했다.
# K3은 출력 변동 폭이 작아 (거의 정상 상태) 상대 오차가 크게 보인다.
const TWO_PHASE_TURBOMACHINES_REFERENCE_LIMITS = (K1=((3e-5, 2e-5, 3e-7), (2e-4, 2e-7, 2e-8), (1e-4, 3e-7, 6e-9)),
    K2=((5e-4, 6e-5, 3e-7), (6e-5, 1e-6, 1e-8), (8e-5, 3e-6, 3e-8)),
    K3=((2e-3, 2e-5, 2e-7), (2e-5, 4e-8, 2e-9), (2e-6, 2e-7, 8e-9)))
# Simscape 기록 (PC R2026a, PR 256)과 비교하는 한계 (rtol 1e-10, 세 풀이기 공통).
# 측정 최대 K1 5.3e-8, K2 7.4e-8, K3 3.9e-8 (모두 DOPRI5, BDF·NDF는 5e-10~6e-9)의 4배를 올림했다.
const TWO_PHASE_TURBOMACHINES_SIMSCAPE_LIMITS = (K1=3e-7, K2=3e-7, K3=2e-7)

"""
    build_two_phase_turbomachines_network(name="K1")

K1 (압축기), K2 (용적형 압축기), K3 (터빈) 회로망이다. 입력은 ω다.
"""
function build_two_phase_turbomachines_network(name="K1")
    case = TWO_PHASE_TURBOMACHINES_CASES[Symbol(name)]
    network = PhysicalNetwork()
    reservoir(pressure, temperature) = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
        energy_spec=:temperature, reservoir_temperature_K=temperature, area_m2=PORT_AREA_M2)
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    add_component!(network, "inlet", reservoir(case.inlet_Pa, case.inlet_K), "n0")
    add_component!(network, "flow", FlowRateSensor2P(), "n0", "a")
    add_component!(network, "source", ControlledAngularVelocitySource(), "s", "ground")
    add_component!(network, "torque", TorqueSensor(), "s", "r")
    machine = Compressor2P()
    if name == "K2"
        machine = PositiveDisplacementCompressor2P()
    elseif name == "K3"
        machine = Turbine2P()
    end
    add_component!(network, "machine", machine, "a", "b", "r", "ground")
    add_component!(network, "inlet_sensor", PressureInternalEnergySensor2P(; internal_energy=true), "a")
    add_component!(network, "chamber", ConstantVolumeChamber2P(; volume_m3=CHAMBER_VOLUME_M3, port_count=1,
        area_A_m2=PORT_AREA_M2, energy_spec=:temperature, initial_pressure_Pa=case.chamber_Pa,
        initial_temperature_K=case.chamber_K), "b", "h")
    add_component!(network, "restriction", LocalRestriction2P(; restriction_type=:fixed,
        restriction_area_m2=case.restriction_m2, area_m2=PORT_AREA_M2), "b", "out")
    add_component!(network, "outlet", reservoir(case.outlet_Pa, case.outlet_K), "out")
    add_component!(network, "outlet_sensor", PressureInternalEnergySensor2P(; temperature=true, internal_energy=true),
        "b")
    return network
end

"""
    build_two_phase_turbomachines_system(name="K1")

사인 입력 ω(t)를 회로망 블록에 이은 시스템이다.
"""
function build_two_phase_turbomachines_system(name="K1")
    case = TWO_PHASE_TURBOMACHINES_CASES[Symbol(name)]
    system = BlockSystem()
    add_block!(system, "speed", SineWave(; amplitude=case.amplitude, bias=case.bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_two_phase_turbomachines_network(name)))
    connect!(system, ("speed", 1), ("net", 1))
    return system
end

"""
    two_phase_turbomachines_reference(name="K1")

같은 회로를 BDF rtol 1e-12로 푼 기록 시각마다의 출력이다.
"""
function two_phase_turbomachines_reference(name="K1")
    times_s = collect(range(0.0, TWO_PHASE_TURBOMACHINES_END_S; length=TWO_PHASE_TURBOMACHINES_STEPS + 1))
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    result = simulate(build_two_phase_turbomachines_system(name), method; t_end=TWO_PHASE_TURBOMACHINES_END_S,
        n_steps=TWO_PHASE_TURBOMACHINES_STEPS)
    return (times_s=times_s, outputs=result.outputs["net"])
end

"""
    two_phase_turbomachines_simscape(name="K1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_two_phase_turbomachines_<name>.csv`가 있으면 읽고,
없으면 nothing이다.
"""
function two_phase_turbomachines_simscape(name="K1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_two_phase_turbomachines_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    two_phase_turbomachines_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행의 변동 폭 (최대 − 최소, 작으면 최대 크기의 1e-6)으로 나눈 값 가운데 최댓값이다.
"""
function two_phase_turbomachines_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        values = reference[row, :]
        scale = max(maximum(values) - minimum(values), 1e-6 * maximum(abs, values))
        worst = max(worst, maximum(abs, outputs[row, :] .- values) / scale)
    end
    return worst
end

end
