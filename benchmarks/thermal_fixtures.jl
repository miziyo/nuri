# 시제품의 부품 추가 순서와 입력 순서를 따라 H1~H6 회로를 만든다.
module ThermalFixtures

using NuriNetwork
using NuriSystem

export build_thermal_system, thermal_stop_s, thermal_reference, thermal_relative_error

const THERMAL_STOP_S = (H1=300.0, H2=600.0, H3=300.0, H4=600.0, H5=200.0, H6=10.0)

"""
    thermal_stop_s(name)

H1~H6의 적분 구간 0 ≤ t ≤ t_end에서 끝 시각 t_end [s]를 반환한다.
"""
thermal_stop_s(name) = getproperty(THERMAL_STOP_S, Symbol(name))

function add_thermal_sensors!(network, mass_node, flow_a, flow_b, auxiliary_a, auxiliary_b)
    # 기록 열의 순서는 질량 온도, 열유량, 보조 온도다.
    add_component!(network, "TempSensor", TemperatureSensor(), mass_node, "ground")
    add_component!(network, "HeatFlowSensor", HeatFlowRateSensor(), flow_a, flow_b)
    add_component!(network, "Aux", TemperatureSensor(), auxiliary_a, auxiliary_b)
    return nothing
end

function add_thermal_signal!(system, name, initial, slope)
    if iszero(slope)
        add_block!(system, name, Constant(initial))
    else
        slope_name = name * "_slope"
        add_block!(system, slope_name, Constant(slope))
        add_block!(system, name, Integrator(initial))
        connect!(system, (slope_name, 1), (name, 1))
    end
    return nothing
end

"""
    build_thermal_system(name)

열 보존식 Σq = 0과 질량의 m c dT/dt = q를 푸는 H1~H6 시스템을 만든다.
출력은 질량 온도 [K], 열유량 [W], 보조 온도 [K] 순이다.
"""
function build_thermal_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    inputs = ()
    if name == "H1"
        add_thermal_sensors!(network, "m", "m", "c", "m", "amb")
        add_component!(network, "M", ThermalMass(; mass_kg=2, specific_heat_J_kg_K=500,
            initial_temperature_K=400), "m")
        add_component!(network, "Amb", TemperatureSource(; temperature_K=300), "amb")
        add_component!(network, "Heater", HeatFlowRateSource(; heat_flow_W=500), "ground", "m")
        add_component!(network, "Conv", ConvectiveHeatTransfer(; area_m2=0.5, coefficient_W_m2_K=20), "c", "amb")
    elseif name == "H2"
        add_thermal_sensors!(network, "m1", "m1", "c", "m2", "ground")
        add_component!(network, "M1", ThermalMass(; specific_heat_J_kg_K=900,
            initial_temperature_K=350), "m1")
        add_component!(network, "M2", ThermalMass(; mass_kg=3, specific_heat_J_kg_K=400,
            initial_temperature_K=300), "m2")
        add_component!(network, "Amb", TemperatureSource(; temperature_K=290), "amb")
        add_component!(network, "Cond", ConductiveHeatTransfer(; conductivity_W_m_K=200, area_m2=1e-3,
            thickness_m=0.02), "c", "m2")
        add_component!(network, "Res", ThermalResistance(; resistance_K_W=0.2), "m2", "amb")
        add_component!(network, "Inf", InfiniteThermalResistance(), "m1", "m2")
        add_component!(network, "Ins", PerfectInsulator(), "m2")
        add_component!(network, "Heater", ControlledHeatFlowRateSource(), "ground", "m1")
        add_thermal_signal!(system, "Q_in", 100.0, 0.0)
        inputs = ("Q_in",)
    elseif name == "H3"
        add_thermal_sensors!(network, "m", "c", "m", "src", "m")
        add_component!(network, "M", ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=1000,
            initial_temperature_K=300), "m")
        add_component!(network, "Src", ControlledTemperatureSource(), "ground", "src")
        add_component!(network, "Cond", ConductiveHeatTransfer(; geometry=:cylindrical,
            conductivity_W_m_K=0.5), "src", "c")
        add_thermal_signal!(system, "T_in", 300.0, 0.5)
        inputs = ("T_in",)
    elseif name == "H4"
        add_thermal_sensors!(network, "m", "m", "r", "m", "amb")
        add_component!(network, "M", ThermalMass(; specific_heat_J_kg_K=500, initial_temperature_K=800), "m")
        add_component!(network, "Amb", TemperatureSource(; temperature_K=300), "amb")
        add_component!(network, "Rad", RadiativeHeatTransfer(; area_m2=0.1, coefficient_W_m2_K4=4.536e-8), "r", "amb")
    elseif name == "H5"
        add_thermal_sensors!(network, "m", "m", "j0", "m", "amb")
        add_component!(network, "M", ThermalMass(; specific_heat_J_kg_K=1000, initial_temperature_K=500), "m")
        add_component!(network, "Amb", TemperatureSource(; temperature_K=300), "amb")
        add_component!(network, "Join", ThermalResistance(; resistance_K_W=0), "j0", "j")
        add_component!(network, "VarRes", VariableThermalResistance(), "j", "amb")
        add_component!(network, "VarConv", ConvectiveHeatTransfer(; coefficient_type=:variable, area_m2=0.2), "j", "amb")
        add_component!(network, "VarCond", ConductiveHeatTransfer(; conductivity_type=:variable, area_m2=0.01,
            thickness_m=0.05), "j", "amb")
        add_thermal_signal!(system, "R_in", 0.5, 0.01)
        add_thermal_signal!(system, "h_in", 10.0, 0.1)
        add_thermal_signal!(system, "k_in", 50.0, 0.5)
        inputs = ("R_in", "h_in", "k_in")
    elseif name == "H6"
        add_thermal_sensors!(network, "m", "m", "c", "m", "amb")
        add_component!(network, "M", ThermalMass(; specific_heat_J_kg_K=200, initial_temperature_K=1100), "m")
        add_component!(network, "Amb", TemperatureSource(; temperature_K=300), "amb")
        add_component!(network, "Cond", ConductiveHeatTransfer(; conductivity_type=:tabulated, area_m2=0.01,
            thickness_m=0.05), "c", "amb")
    else
        throw(ArgumentError("unknown thermal model $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    for (port, source) in enumerate(inputs)
        connect!(system, (source, 1), ("net", port))
    end
    return system
end

"""
    thermal_reference(name; simscape=false)

기록 시각 t [s]와 기준 출력 y(t) = [T, Q, T_aux]를 CSV에서 읽는다.
출력 행렬은 출력 번호 순으로 행을, 기록 시각 순으로 열을 둔다.
"""
function thermal_reference(name; simscape=false)
    prefix = simscape ? "simscape_thermal" : "thermal_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = readlines(path)[2:end]
    records = Matrix{Float64}(undef, 4, length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:4, :])
end

"""
    thermal_relative_error(outputs, reference)

출력별 최대 절대 오차를 해당 기준 출력의 최대 절댓값으로 나눈 뒤 최댓값을 구한다.
즉 maxⱼ(maxᵢ |yⱼᵢ − y_ref,ⱼᵢ| / maxᵢ |y_ref,ⱼᵢ|)를 반환한다.
"""
function thermal_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        reference_row = view(reference, row, :)
        scale = maximum(abs, reference_row)
        error = maximum(abs, view(outputs, row, :) .- reference_row)
        worst = max(worst, error / scale)
    end
    return worst
end

end
