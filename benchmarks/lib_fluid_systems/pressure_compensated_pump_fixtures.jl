# 작업 503g 압력 보상 펌프 (Pressure-Compensated Pump (IL))의 시험 모델 P1 (해석 손실), P2 (다른 매개변수), P3 (손실 표)다.
# 회로: 대기 저장조 n0 → 유량 센서 → a → 펌프 (A = a, B = b, R = s, C = 바닥, X = b, Y = n0) → b.
#   b에 체적실 1e-4 m³ (시작 1 atm)와 고정 국부 조임 (면적 6e-6 m², C_d 0.64, Re_c 150) → n0.
#   축 s는 각속도 원천 ω(t) = 120 + 80 sin(2πt) rad/s가 돌린다. 물성 ρ 870, β 1.5e9, ν 2e-5, 공기 0.
#   빠른 축에서는 b 압력이 설정값을 넘어 용량이 줄고 (압력 보상), 느린 축에서는 최대 용량이다.
# 출력: ṁ (n0에서 a로) [kg/s], p_b [Pa].
# 기준해: 블록 식은 Simscape 탐침 기록으로 단위 시험에서 따로 확인했으므로, 같은 회로를 BDF rtol 1e-12로 푼 기록을 쓴다.
module PressureCompensatedPumpFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, SineWave, add_block!, connect!, simulate

export PRESSURE_COMPENSATED_PUMP_MODELS, PRESSURE_COMPENSATED_PUMP_STEPS, PRESSURE_COMPENSATED_PUMP_END_S,
    PRESSURE_COMPENSATED_PUMP, build_pressure_compensated_pump_system, pressure_compensated_pump_reference,
    pressure_compensated_pump_simscape, pressure_compensated_pump_relative_error

const PRESSURE_COMPENSATED_PUMP_MODELS = ("P1", "P2", "P3")
const PRESSURE_COMPENSATED_PUMP_STEPS = 100
const PRESSURE_COMPENSATED_PUMP_END_S = 2.0
const IL_FLUID = (density_kg_m3=870, bulk_modulus_Pa=1.5e9, kinematic_viscosity_m2_s=2e-5, air_fraction=0)
const CC_PER_REV = 1e-6 / (2π)
const RPM = 2π / 60
# 모델마다 펌프 매개변수.
const PRESSURE_COMPENSATED_PUMP = (
    P1=(;),
    P2=(maximum_displacement_m3_rad=25CC_PER_REV, minimum_displacement_m3_rad=2CC_PER_REV, set_pressure_Pa=8e6,
        pressure_range_Pa=1e6, smoothing_factor=0.3, nominal_displacement_m3_rad=28CC_PER_REV,
        nominal_speed_rad_s=1500RPM, nominal_pressure_Pa=12e6, volumetric_efficiency=0.9, no_load_torque_N_m=0.4,
        mechanical_efficiency=0.85, pressure_threshold_Pa=2e4, speed_threshold_rad_s=150RPM),
    P3=(loss_model=:tabulated_loss,),
)

function pressure_compensated_pump_network(name)
    keywords = getproperty(PRESSURE_COMPENSATED_PUMP, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "s", "ground")
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FLUID...), "n0")
    add_component!(network, "atmosphere", ReservoirIL(), "n0")
    add_component!(network, "flow", FlowRateSensorIL(), "n0", "a")
    add_component!(network, "pump", PressureCompensatedPumpIL(; keywords...), "a", "b", "s", "ground", "b", "n0")
    add_component!(network, "chamber", ConstantVolumeChamberIL(; volume_m3=1e-4, initial_pressure_Pa=101325), "b")
    add_component!(network, "load", LocalRestrictionIL(; restriction_type=:fixed, restriction_area_m2=6e-6), "b", "n0")
    add_component!(network, "sensor", PressureSensorIL(; pressure_measure=:absolute), "b")
    return network
end

"""
    build_pressure_compensated_pump_system(name)

출력: ṁ [kg/s], p_b [Pa].
"""
function build_pressure_compensated_pump_system(name)
    system = BlockSystem()
    add_block!(system, "speed", SineWave(; amplitude=80.0, bias=120.0, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(pressure_compensated_pump_network(name)))
    connect!(system, ("speed", 1), ("net", 1))
    return system
end

"""
    pressure_compensated_pump_reference(name)

같은 회로를 BDF (rtol 1e-12)로 푼 기록 시각마다의 출력이다.
"""
function pressure_compensated_pump_reference(name)
    times_s = collect(range(0.0, PRESSURE_COMPENSATED_PUMP_END_S; length=PRESSURE_COMPENSATED_PUMP_STEPS + 1))
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    result = simulate(build_pressure_compensated_pump_system(name), method; t_end=PRESSURE_COMPENSATED_PUMP_END_S,
        n_steps=PRESSURE_COMPENSATED_PUMP_STEPS)
    return (times_s=times_s, outputs=result.outputs["net"])
end

"""
    pressure_compensated_pump_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_pressure_compensated_pump_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function pressure_compensated_pump_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_pressure_compensated_pump_$name.csv")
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
    pressure_compensated_pump_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
"""
function pressure_compensated_pump_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    return worst
end

end
