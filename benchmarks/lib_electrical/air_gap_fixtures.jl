# 작업 313b: Rotating Air Gap, Magnetic Rotor 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312z_probe.m의 magnetic_cases와 같다
# (docs/problems/312z-pc-probe.md 6~7절). Simscape 포트 L1 (R)은 고정 축, L2 (C)는 2π rad/s로 도는 축이다.
# Rotating Air Gap은 N과 기준 사이에 일정한 기자력을 건다. Magnetic Rotor는 치마다 N_n과 기준 사이에
# Reluctance (기본값: g 1 mm, 면적 0.01 m², μ_r 1)를 단다. S 포트는 모두 기준이다.
module ElectricalAirGapFixtures

using NuriNetwork
using NuriSystem

export AIR_GAP_CASES, air_gap_system, record_air_gap, air_gap_errors

# Simscape 'mg_other' 매개변수 (Nr 4, Ns 6, g 2 mm, lm 4 mm, r 50 mm, l 30 mm, mur 1.2, B0 0.5 T).
const OTHER = (; rotor_pole_pairs=4, stator_teeth=6, air_gap_m=2e-3, magnet_thickness_m=4e-3, rotor_radius_m=0.05,
    stack_length_m=0.03, relative_permeability=1.2, remanent_flux_density_T=0.5)

# 이름 => (부품, 키워드, 기자력 [A], 끝 시각 [s], 걸음 수)
const AIR_GAP_CASES = Dict{String, NamedTuple}(
    "mg_gap0" => (; block=:gap, keywords=(;), mmf_A=0.0, stop=1.0, steps=1000),
    "mg_gap1000" => (; block=:gap, keywords=(;), mmf_A=1000.0, stop=1.0, steps=1000),
    "mg_slot3" => (; block=:gap, keywords=(; tooth_number=3), mmf_A=1000.0, stop=1.0, steps=1000),
    "mg_other" => (; block=:gap, keywords=OTHER, mmf_A=1000.0, stop=1.0, steps=1000),
    "mg_rotor" => (; block=:rotor, keywords=(;), mmf_A=0.0, stop=1.0, steps=500))

const SPEED_RAD_S = 2pi

function air_gap_system(name; keywords...)
    case = AIR_GAP_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    # 입력 1: C 축 각속도 ω_C − 0 = 2π rad/s.
    add_component!(network, "drive", ControlledAngularVelocitySource(), "shaft", "ground")
    if case.block === :gap
        # 입력 2: 기자력 mmf_N − 0.
        add_component!(network, "mmf", ControlledMMFSource(), "north", "ground")
        add_component!(network, "gap", RotatingAirGap(; case.keywords..., instrumented=true, keywords...), "ground",
            "shaft", "north", "ground")
    else
        rotor = MagneticRotor(; case.keywords..., instrumented=true, keywords...)
        teeth = rotor.geometry.stator_teeth
        norths = ["tooth$n" for n in 1:teeth]
        souths = fill("ground", teeth)
        add_component!(network, "rotor", rotor, "ground", "shaft", norths..., souths...)
        for n in 1:teeth
            add_component!(network, "reluctance$n", Reluctance(), "tooth$n", "ground")
        end
    end
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "speed", Constant(SPEED_RAD_S))
    connect!(system, ("speed", 1), ("net", 1))
    if case.block === :gap
        add_block!(system, "ampere", Constant(case.mmf_A))
        connect!(system, ("ampere", 1), ("net", 2))
    end
    return system
end

function record_air_gap(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312z_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# 기록 열 이름 (회로망 출력 순서).
function air_gap_columns(name)
    case = AIR_GAP_CASES[name]
    if case.block === :gap
        return ["mmf_A", "flux_Wb", "torque_Nm", "angle_deg"]
    end
    teeth = MagneticRotor(; case.keywords...).geometry.stator_teeth
    columns = String[]
    for n in 1:teeth
        push!(columns, "mmf$(n)_A", "flux$(n)_Wb", "torque$(n)_Nm")
    end
    push!(columns, "angle_deg")
    return columns
end

# 열마다 최대 차이 (기록 단위). 모든 점을 비교한다.
function air_gap_errors(name, solver; keywords...)
    record = record_air_gap(name)
    times_s = record["t_s"]
    result = simulate(air_gap_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    columns = air_gap_columns(name)
    errors = Dict(column => maximum(abs, values[row, :] .- record[column]) for (row, column) in enumerate(columns))
    return errors, values, record
end

end
