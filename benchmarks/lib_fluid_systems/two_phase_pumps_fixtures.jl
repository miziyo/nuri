# 작업 510 2상 유체 펌프의 시험 모델 Q1 (고정 용량), Q2 (가변 용량), Q3 (원심 펌프, 해석 곡선)다.
# 회로: 물성 블록 (물) n0, 저장조 n0 (1 MPa, 300 K) → 유량 센서 → a → 펌프 (A = a, B = b) → b → 국부 조임 (고정 면적
# 2e-5 m²) → 저장조 out (1 MPa, 300 K). b에 체적실 (1e-4 m³, 포트 1개, 시작 1 MPa, 300 K)이 있다. 모든 포트 면적 0.01 m².
# 축: 각속도 원천 ω(t) = 150 + 60 sin(2πt) rad/s가 s를 돌리고, 토크 센서 s → r, 펌프 R = r, C = 바닥이다.
# Q2의 용량 입력은 D(t) = 4e-6 + 2e-6 sin(4πt) m³/rad다. 펌프 매개변수는 블록 기본값이다 (해석 손실, 해석 곡선).
# Q3는 ω(t) = 185 + 60 sin(2πt) rad/s, 조임 면적 1e-4 m²다 (원심 펌프 기본 곡선의 기준 속도 1770 rpm 근처).
# 출력: ṁ (n0 → a) [kg/s], Φ (n0 → a) [W], τ (s → r) [N·m], p_a [Pa], u_a [J/kg], p_b [Pa], T_b [K], u_b [J/kg].
# 기준해: 같은 회로 BDF rtol 1e-12 (2상 체적실과 조임 식을 따로 다시 세우지 않는다). 펌프 식 자체는 단위 시험에서
# 이 기록의 포트 상태로 문서 식 ṁ = ρ̄ D ω − K ρ̄ Δp/μ̄ · μ_nom, τ = D Δp + 마찰을 다시 계산해 따로 확인한다.
module TwoPhasePumpsFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

export TWO_PHASE_PUMPS_MODELS, TWO_PHASE_PUMPS_STEPS, TWO_PHASE_PUMPS_END_S, TWO_PHASE_PUMPS_REFERENCE_LIMITS,
    TWO_PHASE_PUMPS_SIMSCAPE_LIMITS,
    TWO_PHASE_PUMP_SPEED, TWO_PHASE_PUMP_DISPLACEMENT, CENTRIFUGAL_PUMP_SPEED, build_two_phase_pumps_network, build_two_phase_pumps_system,
    two_phase_pumps_reference, two_phase_pumps_simscape, two_phase_pumps_relative_error

const TWO_PHASE_PUMPS_MODELS = ("Q1", "Q2", "Q3")
const TWO_PHASE_PUMPS_STEPS = 100
const TWO_PHASE_PUMPS_END_S = 1.0
const PRESSURE_PA = 1e6
const TEMPERATURE_K = 300.0
const PORT_AREA_M2 = 0.01
# ω(t) = 진폭 sin(2πνt) + 바탕 [rad/s], D(t) [m³/rad]: (진폭, 바탕, 진동수 Hz).
const TWO_PHASE_PUMP_SPEED = (60.0, 150.0, 1.0)
const TWO_PHASE_PUMP_DISPLACEMENT = (2e-6, 4e-6, 2.0)
const CENTRIFUGAL_PUMP_SPEED = (60.0, 185.0, 1.0)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# Q1, Q2는 PR 224 (main)의 한계다 (AGENTS.md: 허용 오차를 바꾸지 않는다). 평균 꼴을 고친 뒤 측정값도 모두 이 안이다.
# Q3은 새 모델이라 측정값의 4배를 유효숫자 한 자리로 올림했다.
const TWO_PHASE_PUMPS_REFERENCE_LIMITS = (Q1=((7e-6, 5e-8, 2e-9), (4e-6, 4e-8, 2e-9), (7e-6, 2e-7, 2e-9)),
    Q2=((5e-6, 4e-8, 2e-9), (2e-6, 8e-8, 2e-9), (2e-5, 2e-7, 2e-9)),
    Q3=(nothing, (2e-5, 3e-7, 3e-9), (3e-5, 3e-7, 3e-9)))
# Simscape 기록 (PC R2026a, PR 242)과 비교하는 한계 (rtol 1e-10). 측정 최대 Q1 5.0e-7, Q2 4.8e-7, Q3 1.2e-6의 4배를 올림했다.
# 남은 최대 차이는 모두 u_b 행이다 (절대 2.4e-6 J/kg 이하, 변동 폭이 작아 상대값이 커진다).
const TWO_PHASE_PUMPS_SIMSCAPE_LIMITS = (Q1=3e-6, Q2=2e-6, Q3=5e-6)
# Q3는 DOPRI5를 돌리지 않는다. 원심 펌프 곡선은 q ≤ 0에서 평평해 ∂Δp/∂ṁ = 0이다. 체적실 압력 p_b가 차단 양정을 넘는
# 시험 단계 상태에서 ṁ이 정해지지 않아 회로망 행렬이 특이해진다 (BDF, NDF는 그런 시험 상태를 만들지 않는다).

"""
    build_two_phase_pumps_network(name="Q1")

Q1 (고정 용량), Q2 (가변 용량), Q3 (원심 펌프) 회로망이다. 입력은 ω (Q2는 그다음 D)다.
"""
function build_two_phase_pumps_network(name="Q1")
    network = PhysicalNetwork()
    reservoir() = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=PRESSURE_PA, energy_spec=:temperature,
        reservoir_temperature_K=TEMPERATURE_K, area_m2=PORT_AREA_M2)
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n0")
    add_component!(network, "inlet", reservoir(), "n0")
    add_component!(network, "flow", FlowRateSensor2P(), "n0", "a")
    add_component!(network, "source", ControlledAngularVelocitySource(), "s", "ground")
    add_component!(network, "torque", TorqueSensor(), "s", "r")
    pump = FixedDisplacementPump2P()
    if name == "Q2"
        pump = VariableDisplacementPump2P()
    elseif name == "Q3"
        pump = CentrifugalPump2P()
    end
    add_component!(network, "pump", pump, "a", "b", "r", "ground")
    add_component!(network, "inlet_sensor", PressureInternalEnergySensor2P(; internal_energy=true), "a")
    add_component!(network, "chamber", ConstantVolumeChamber2P(; volume_m3=1e-4, port_count=1, area_A_m2=PORT_AREA_M2,
        energy_spec=:temperature, initial_pressure_Pa=PRESSURE_PA, initial_temperature_K=TEMPERATURE_K), "b", "h")
    add_component!(network, "restriction", LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=name == "Q3" ? 1e-4 : 2e-5,
        area_m2=PORT_AREA_M2), "b", "out")
    add_component!(network, "outlet", reservoir(), "out")
    add_component!(network, "outlet_sensor", PressureInternalEnergySensor2P(; temperature=true, internal_energy=true),
        "b")
    return network
end

"""
    build_two_phase_pumps_system(name="Q1")

사인 입력 ω(t) (Q2는 D(t)도)를 회로망 블록에 이은 시스템이다.
"""
function build_two_phase_pumps_system(name="Q1")
    system = BlockSystem()
    amplitude, bias, frequency = name == "Q3" ? CENTRIFUGAL_PUMP_SPEED : TWO_PHASE_PUMP_SPEED
    add_block!(system, "speed", SineWave(; amplitude, bias, frequency_Hz=frequency, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_two_phase_pumps_network(name)))
    connect!(system, ("speed", 1), ("net", 1))
    if name == "Q2"
        amplitude, bias, frequency = TWO_PHASE_PUMP_DISPLACEMENT
        add_block!(system, "displacement", SineWave(; amplitude, bias, frequency_Hz=frequency, phase_rad=0.0))
        connect!(system, ("displacement", 1), ("net", 2))
    end
    return system
end

"""
    two_phase_pumps_reference(name="Q1")

같은 회로를 BDF rtol 1e-12로 푼 기록 시각마다의 출력이다.
"""
function two_phase_pumps_reference(name="Q1")
    times_s = collect(range(0.0, TWO_PHASE_PUMPS_END_S; length=TWO_PHASE_PUMPS_STEPS + 1))
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    result = simulate(build_two_phase_pumps_system(name), method; t_end=TWO_PHASE_PUMPS_END_S,
        n_steps=TWO_PHASE_PUMPS_STEPS)
    return (times_s=times_s, outputs=result.outputs["net"])
end

"""
    two_phase_pumps_simscape(name="Q1")

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_two_phase_pumps_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function two_phase_pumps_simscape(name="Q1")
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_two_phase_pumps_$name.csv")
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
    two_phase_pumps_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행의 변동 폭 (최대 − 최소, 작으면 최대 크기)으로 나눈 값 가운데 최댓값이다.
"""
function two_phase_pumps_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        values = reference[row, :]
        scale = max(maximum(values) - minimum(values), 1e-6 * maximum(abs, values))
        worst = max(worst, maximum(abs, outputs[row, :] .- values) / scale)
    end
    return worst
end

end
