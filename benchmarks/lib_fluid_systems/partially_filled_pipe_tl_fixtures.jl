# 작업 501m 부분 충전 관 (TL)의 시험 모델 TPF1, TPF2다.
# 회로 (MATLAB simscape_lib_fluid_systems_partially_filled_pipe_tl.m과 같다): 물 표 (섞인 공기 0.5 %).
#   대기 저장조 n0 (313.15 K, 면적 0.01) = 관 A 쪽 (유량 센서 a → n0). 압력 입력 저장조 nb (288.15 K, 면적 0.01,
#   p = p_atm + 34500 + 17250 sin(πt) Pa) → 유량 센서 → b → 관 B. b에 온도 센서.
#   관은 기본값 (길이 5, 면적 0.01, D_h 0.1128, H 5, L_add 1, ε 15e-6), 시작 수위 5 m, 시작 온도 303.15 K.
#   숨은 압력 p̃의 시작값은 시작 평균 압력 (p_atm + (p_atm + 34500))/2다 (Simscape 시작 식).
#   액위 신호 AL: TPF1 = 1 m (늘 잠김), TPF2 = 0.5 sin(πt/2 + π/4) m (1.5 s에 드러나 2.48~2.70 s에 넘치고 3.5 s에 다시 잠긴다).
# 출력: a → n0 유량 (= −ṁ_A), ṁ_B [kg/s], 관 수위 l [m], b 절점 온도 [K].
# 기준해: 블록 식은 단위 시험에서 Simscape 탐침 기록으로 따로 확인했으므로 같은 회로를 BDF rtol 1e-12로 푼 기록을 쓴다.
module PartiallyFilledPipeTLFixtures

using NuriNetwork
using NuriODE: BDF
using NuriSystem: BlockSystem, Constant, SineWave, add_block!, connect!, simulate

include(joinpath(dirname(@__DIR__), "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures: thermal_liquid_water_table_keywords

export PARTIALLY_FILLED_PIPE_TL_MODELS, PARTIALLY_FILLED_PIPE_TL_STEPS, PARTIALLY_FILLED_PIPE_TL_END_S,
    build_partially_filled_pipe_tl_system, partially_filled_pipe_tl_reference, partially_filled_pipe_tl_simscape,
    partially_filled_pipe_tl_errors

const PARTIALLY_FILLED_PIPE_TL_MODELS = ("TPF1", "TPF2")
const PARTIALLY_FILLED_PIPE_TL_STEPS = 200
const PARTIALLY_FILLED_PIPE_TL_END_S = 4.0
const ATMOSPHERE_PA = 101325.0
# u1 = 34500 + 17250 sin(πt) [Pa] (IL PF2의 1.15배).
const B_PRESSURE = (amplitude=17250.0, bias=34500.0, frequency_Hz=0.5)
# TPF2 AL = 0.5 sin(πt/2 + π/4) [m].
const LEVEL_SIGNAL = (amplitude=0.5, frequency_Hz=0.25, phase_rad=π / 4)
const PIPE = (length_m=5.0, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5.0, initial_level_m=5.0,
    gravity_m_s2=9.81, added_length_m=1.0, roughness_m=15e-6, laminar_reynolds=2000.0, turbulent_reynolds=4000.0,
    shape_factor=64.0, initial_temperature_K=303.15, initial_pressure_Pa=ATMOSPHERE_PA + B_PRESSURE.bias / 2)

function partially_filled_pipe_tl_network()
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; thermal_liquid_water_table_keywords()...), "n0")
    add_component!(network, "atmosphere", ReservoirTL(; reservoir_temperature_K=313.15), "n0")
    add_component!(network, "source", ReservoirTL(; pressure_input=true, reservoir_temperature_K=288.15), "nb")
    add_component!(network, "flow_a", FlowRateSensorTL(; energy_flow=false), "a", "n0")
    add_component!(network, "flow_b", FlowRateSensorTL(; energy_flow=false), "nb", "b")
    add_component!(network, "pipe", PartiallyFilledPipeTL(; PIPE...), "a", "b")
    add_component!(network, "state_b", PressureTemperatureSensorTL(; pressure=false, temperature=true), "b")
    return network
end

"""
    build_partially_filled_pipe_tl_system(name)

입력: (1) B 저장조 압력 p_atm + u1, (2) AL. 출력: a → n0 유량, ṁ_B [kg/s], 관 수위 [m], b 온도 [K].
"""
function build_partially_filled_pipe_tl_system(name)
    system = BlockSystem()
    add_block!(system, "pressure", SineWave(; amplitude=B_PRESSURE.amplitude, bias=ATMOSPHERE_PA + B_PRESSURE.bias,
        frequency_Hz=B_PRESSURE.frequency_Hz, phase_rad=0.0))
    if name == "TPF1"
        add_block!(system, "level", Constant(1.0))
    else
        add_block!(system, "level", SineWave(; amplitude=LEVEL_SIGNAL.amplitude, bias=0.0,
            frequency_Hz=LEVEL_SIGNAL.frequency_Hz, phase_rad=LEVEL_SIGNAL.phase_rad))
    end
    add_block!(system, "net", NetworkBlock(partially_filled_pipe_tl_network()))
    connect!(system, ("pressure", 1), ("net", 1))
    connect!(system, ("level", 1), ("net", 2))
    return system
end

"""
    partially_filled_pipe_tl_reference(name)

같은 회로를 BDF (rtol 1e-12, atol 1e-15)로 푼 기록 시각마다의 출력이다.
"""
function partially_filled_pipe_tl_reference(name)
    method = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)
    result = simulate(build_partially_filled_pipe_tl_system(name), method; t_end=PARTIALLY_FILLED_PIPE_TL_END_S,
        n_steps=PARTIALLY_FILLED_PIPE_TL_STEPS)
    return (times_s=result.t, outputs=result.outputs["net"])
end

"""
    partially_filled_pipe_tl_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_partially_filled_pipe_tl_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function partially_filled_pipe_tl_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_partially_filled_pipe_tl_$name.csv")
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
    partially_filled_pipe_tl_errors(outputs, reference)

(유량·수위 오차, 온도 오차 [K])다. 유량과 수위는 행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값의 최댓값,
온도는 최대 절대 오차다.
"""
function partially_filled_pipe_tl_errors(outputs, reference)
    worst = 0.0
    for row in 1:3
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / maximum(abs, reference[row, :]))
    end
    temperature_error = maximum(abs, outputs[4, :] .- reference[4, :])
    return worst, temperature_error
end

end
