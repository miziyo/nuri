# 작업 312r: Magnetic Core 시험 모델과 Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_312r_probe.m의 core_cases와 같다 (docs/problems/312r-pc-probe.md 1절).
# 기자력 구동: Controlled MMF Source (N → 접지). 권선 구동: 5 V (진폭) 50 Hz → 5 Ω → Winding (100회) → 접지.
# 열: 열 질량 1 mJ/K, 0.05 W/K로 300 K 외기에 식힌다.
module ElectricalMagneticCoreFixtures

using NuriNetwork
using NuriSystem

export CORE_CASES, core_system, record_core, core_columns

# 이름 => (부품 키워드, 구동 (:mmf 진폭, :minor, :winding), 열, 끝 시각, 걸음 수, 비교 판정)
const CORE_CASES = Dict{String, Tuple}(
    "mc_minor" => ((;), :minor, false, 0.04, 8000),
    "mc_average" => ((; averaging_period_s=2e-2), 96.0, false, 0.06, 6000),
    "mc_eddy_mmf" => ((; eddy=true), 96.0, false, 0.06, 6000),
    "mc_ja" => ((;), :winding, false, 0.06, 3000),
    "mc_heat" => ((;), :winding, true, 0.06, 3000))

function core_system(name; keywords...)
    core_keywords, drive, heat, _, _ = CORE_CASES[name]
    network = PhysicalNetwork()
    system = BlockSystem()
    if drive === :winding
        add_component!(network, "supply", ControlledVoltageSource(), "s", "ground")
        add_component!(network, "series", Resistor(; resistance_Ohm=5.0), "s", "p")
        add_component!(network, "i_winding", CurrentSensor(), "p", "w")
        add_component!(network, "winding", Winding(; turns=100), "w", "ground", "n", "ground")
    else
        add_component!(network, "drive", ControlledMMFSource(), "n", "ground")
    end
    if heat
        add_component!(network, "core", MagneticCore(; core_keywords..., thermal=true, thermal_mass_J_K=1e-3,
            keywords...), "n", "ground", "h")
        add_component!(network, "cooling", ConvectiveHeatTransfer(; area_m2=1.0, coefficient_W_m2_K=0.05), "h", "ambient")
        add_component!(network, "ambient", TemperatureSource(; temperature_K=300.0), "ambient")
        add_component!(network, "t_core", TemperatureSensor(), "h", "ground")
    else
        add_component!(network, "core", MagneticCore(; core_keywords..., keywords...), "n", "ground")
    end
    add_block!(system, "net", NetworkBlock(network))
    if drive === :minor
        add_block!(system, "fundamental", SineWave(; amplitude=20.0, frequency_Hz=50))
        add_block!(system, "third", SineWave(; amplitude=12.0, frequency_Hz=150))
        add_block!(system, "drive_signal", Sum([1, 1]))
        connect!(system, ("fundamental", 1), ("drive_signal", 1))
        connect!(system, ("third", 1), ("drive_signal", 2))
    else
        amplitude = drive === :winding ? 5.0 : drive
        add_block!(system, "drive_signal", SineWave(; amplitude=amplitude, frequency_Hz=50))
    end
    connect!(system, ("drive_signal", 1), ("net", 1))
    return system
end

function record_core(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312r_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# (기록 열, 회로망 출력 행). 부품 출력 [H, B, M, P_h, P_e] 앞에 권선 전류 센서, 뒤에 온도 센서가 있다.
function core_columns(name)
    _, drive, heat, _, _ = CORE_CASES[name]
    offset = drive === :winding ? 1 : 0
    columns = [("H_A_per_m", offset + 1), ("B_T", offset + 2), ("M_A_per_m", offset + 3),
        ("hysteresis_loss_W", offset + 4)]
    if drive === :winding
        pushfirst!(columns, ("winding_A", 1))
    end
    if CORE_CASES[name][1] == (; eddy=true)
        push!(columns, ("eddy_loss_W", offset + 5))
    end
    if heat
        push!(columns, ("T_K", offset + 6))
    end
    return columns
end

end
