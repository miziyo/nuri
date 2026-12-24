# 작업 313e: Environment Parameters 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_313c_probe.m의 environment_cases와 같다
# (docs/problems/313c-pc-probe.md 7절). 전압원 d-ground를 0 → 1 s에 first → last로 올린다. 소자는 d와 ground 사이,
# 환경 블록은 d에 단다. 기록 열 [v_V, supply_current_A] (전원 전류 = −소자 전류).
# - en_diode*: SPICE Diode (IS 1e-12, RS 0.5, N 1.2), −5 → 0.7 V. 환경 없음 / 350 K / GMIN 1e-6 S.
# - en_nmos*: SPICE NMOS (VTO 1, KP 2e-3, LAMBDA 0.02, IS 1e-13), 게이트 3 V, 드레인 −0.4 → 5.6 V, 소스·벌크 ground.
#   환경 없음 / 350 K, GMIN 1e-6 S.
# - en_resistor_hot: SPICE Resistor (100 Ω, TC1 0.004, TC2 1e-5), 350 K.
module ElectricalEnvironmentFixtures

using NuriNetwork
using NuriSystem

export ENVIRONMENT_CASES, environment_system, record_environment, environment_errors

const ENVIRONMENT_CASES = Dict{String, NamedTuple}(
    "en_diode" => (; device=:diode, environment=nothing, first_V=-5.0, last_V=0.7),
    "en_diode_hot" => (; device=:diode, environment=(350.0, 1e-12), first_V=-5.0, last_V=0.7),
    "en_diode_gmin" => (; device=:diode, environment=(300.15, 1e-6), first_V=-5.0, last_V=0.7),
    "en_nmos" => (; device=:nmos, environment=nothing, first_V=-0.4, last_V=5.6),
    "en_nmos_hot" => (; device=:nmos, environment=(350.0, 1e-6), first_V=-0.4, last_V=5.6),
    "en_resistor_hot" => (; device=:resistor, environment=(350.0, 1e-12), first_V=-5.0, last_V=0.7))

function environment_device(kind)
    if kind === :diode
        return SpiceDiode(; IS=1e-12, RS=0.5, N=1.2)
    elseif kind === :nmos
        return SpiceNMOS(; VTO=1, KP=2e-3, LAMBDA=0.02, IS=1e-13)
    end
    return SpiceResistor(; resistance_Ohm=100, first_coefficient_1_K=0.004, second_coefficient_1_K2=1e-5)
end

function environment_system(name)
    case = ENVIRONMENT_CASES[name]
    network = PhysicalNetwork()
    add_component!(network, "supply", PiecewiseLinearVoltageSource(; times_s=[0.0, 1.0],
        voltages_V=[case.first_V, case.last_V]), "d", "ground")
    add_component!(network, "v", VoltageSensor(), "d", "ground")
    add_component!(network, "i", CurrentSensor(), "d", "x")
    device = environment_device(case.device)
    if case.device === :nmos
        add_component!(network, "gate", DCVoltageSource(; voltage_V=3.0), "g", "ground")
        add_component!(network, "device", device, "g", "x", "ground", "ground")
    else
        add_component!(network, "device", device, "x", "ground")
    end
    if case.environment !== nothing
        temperature_K, conductance_S = case.environment
        add_component!(network, "environment", EnvironmentParameters(; temperature_K,
            minimum_conductance_S=conductance_S), "d")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function record_environment(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_313c_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# 소자 전류의 상대 차이: 점마다 |Nuri − 기록|/max(|기록|, 1e-15 A)의 최댓값과 전압의 최대 차이 [V].
function environment_errors(name, solver)
    record = record_environment(name)
    times_s = record["t_s"]
    result = simulate(environment_system(name), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    values = result.outputs["net"]
    voltage_V = maximum(abs, values[1, :] .- record["v_V"])
    device_A = -record["supply_current_A"]
    current = maximum(abs.(values[2, :] .- device_A) ./ max.(abs.(device_A), 1e-15))
    return (; voltage_V, current), values, record
end

end
