# 311o. 단일 입자 전지의 전극 표와 격자 수를 기존 Nuri 부품에 연결한다.
# 두 전극의 개방 전위 표는 각 예제에서 읽는다. Nuri의 기본 곡선으로 대신하지 않는다.

const PARTICLE_SCALARS = (
    "anode_thickness_m" => "ThicknessAnode",
    "separator_thickness_m" => "ThicknessSeparator",
    "cathode_thickness_m" => "ThicknessCathode",
    "electrode_area_m2" => "ElectrodePlateArea",
    "anode_particle_radius_m" => "ParticleRadiusAnode",
    "cathode_particle_radius_m" => "ParticleRadiusCathode",
    "anode_volume_fraction" => "ActiveMaterialVolumeFractionAnode",
    "cathode_volume_fraction" => "ActiveMaterialVolumeFractionCathode",
    "anode_max_concentration_mol_m3" => "MaximumConcentrationAnode",
    "cathode_max_concentration_mol_m3" => "MaximumConcentrationCathode",
    "anode_min_stoichiometry" => "MinimumStoichiometryAnode",
    "anode_max_stoichiometry" => "MaximumStoichiometryAnode",
    "cathode_min_stoichiometry" => "MinimumStoichiometryCathode",
    "cathode_max_stoichiometry" => "MaximumStoichiometryCathode",
    "anode_diffusivity_m2_s" => "ActiveMaterialDiffusionCoefficientAnode",
    "cathode_diffusivity_m2_s" => "ActiveMaterialDiffusionCoefficientCathode",
    "anode_conductivity_S_m" => "ConductivityAnode",
    "cathode_conductivity_S_m" => "ConductivityCathode",
    "current_collector_resistance_Ohm" => "CurrentCollectorResistance",
    "anode_electrolyte_volume_fraction" => "ElectrolyteVolumeFractionAnode",
    "separator_electrolyte_volume_fraction" => "ElectrolyteVolumeFractionSeparator",
    "cathode_electrolyte_volume_fraction" => "ElectrolyteVolumeFractionCathode",
    "electrolyte_conductivity_S_m" => "ElectrolyteConductivity",
    "transference_number" => "TransferenceNumber",
    "electrolyte_diffusivity_m2_s" => "ElectrolyteDiffusionCoefficient",
    "anode_rate_constant" => "ChargeTransferRateAnode",
    "cathode_rate_constant" => "ChargeTransferRateCathode",
    "thermal_mass_J_K" => "BatteryThermalMass",
    "reference_temperature_K" => "ArrheniusReferenceTemperature",
    "anode_diffusivity_activation_J_mol" => "ActiveMaterialDiffusionActivationEnergyAnode",
    "cathode_diffusivity_activation_J_mol" => "ActiveMaterialDiffusionActivationEnergyCathode",
    "electrolyte_diffusivity_activation_J_mol" => "ElectrolyteDiffusionActivationEnergy",
    "anode_conductivity_activation_J_mol" => "ConductivityActivationEnergyAnode",
    "cathode_conductivity_activation_J_mol" => "ConductivityActivationEnergyCathode",
    "electrolyte_conductivity_activation_J_mol" => "ElectrolyteConductivityActivationEnergy",
    "anode_rate_activation_J_mol" => "ChargeTransferActivationEnergyAnode",
    "cathode_rate_activation_J_mol" => "ChargeTransferActivationEnergyCathode",
)

const PARTICLE_COUNTS = (
    "anode_electrolyte_cells" => "ElectrolyteLayerCountAnode",
    "separator_electrolyte_cells" => "ElectrolyteLayerCountSeparator",
    "cathode_electrolyte_cells" => "ElectrolyteLayerCountCathode",
    "anode_shells" => "ShellCountAnode",
    "cathode_shells" => "ShellCountCathode",
)

function battery_field(netlist, block, key)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "배터리 매개변수 $key 누락"))
    end
    try
        return physical_value(netlist, block, block.parameters[key])
    catch problem
        if problem isa ArgumentError
            throw(UnsupportedBlock(block.path, "배터리 매개변수 $key 값을 읽을 수 없음. $(problem.msg)"))
        end
        rethrow()
    end
end

function battery_number(netlist, block, key)
    value = battery_field(netlist, block, key).value
    if !isa(value, Float64) || !isfinite(value)
        throw(UnsupportedBlock(block.path, "배터리 매개변수 $key 값이 유한한 수가 아님"))
    end
    return value
end

function battery_vector(netlist, block, key)
    values = battery_field(netlist, block, key).value
    if !isa(values, Matrix{Float64}) || minimum(size(values)) != 1 || length(values) < 2 || !all(isfinite, values)
        throw(UnsupportedBlock(block.path, "배터리 매개변수 $key 값이 유한한 행 또는 열 벡터가 아님"))
    end
    return vec(values)
end

function particle_ocv!(params, netlist, block)
    axis = battery_field(netlist, block, "StoichiometryBreakpointsSpecification").value
    if axis == "normalized"
        # z = (x − x_min) / (x_max − x_min). 각 전극의 농도에서 z를 구하는 일은 부품이 한다.
        points = battery_vector(netlist, block, "NormalizedStoichiometryBreakpoints")
        params["anode_ocv_points"] = points
        params["cathode_ocv_points"] = copy(points)
        params["anode_ocv_V"] = battery_vector(netlist, block, "OpenCircuitPotentialAnode")
        params["cathode_ocv_V"] = battery_vector(netlist, block, "OpenCircuitPotentialCathode")
    elseif axis == "absolute"
        # x = c/c_max. 두 전극의 점 개수와 간격이 달라도 된다.
        params["anode_ocv_points"] = battery_vector(netlist, block, "AbsoluteStoichiometryBreakpointsAnode")
        params["cathode_ocv_points"] = battery_vector(netlist, block, "AbsoluteStoichiometryBreakpointsCathode")
        params["anode_ocv_V"] = battery_vector(netlist, block, "OpenCircuitPotentialAbsoluteAnode")
        params["cathode_ocv_V"] = battery_vector(netlist, block, "OpenCircuitPotentialAbsoluteCathode")
    else
        throw(UnsupportedBlock(block.path, "단일 입자 전지 전위표의 축을 옮길 수 없음"))
    end
    params["ocv_axis"] = axis
    return nothing
end

function single_particle_parameters(netlist, block)
    for (key, expected) in ("ExtrapolationMethod" => "nearest", "InnerSEIMethod" => "none", "PlatingMethod" => "none")
        if battery_field(netlist, block, key).value != expected
            throw(UnsupportedBlock(block.path, "단일 입자 전지는 $key 설정이 $expected 일 때만 옮김"))
        end
    end
    # 서로 다른 초기 조건을 조용히 버리면 첫 시점부터 다른 회로를 풀 수 있다.
    for (key, text) in block.parameters
        if key in ("stateOfCharge", "batteryTemperature", "averageElectrolyteConcentration")
            continue
        end
        if occursin(r"\(specify on, \w+\)$", text)
            throw(UnsupportedBlock(block.path, "단일 입자 전지의 $key 초기 조건을 옮길 수 없음"))
        end
    end
    params = Dict{String, Any}("type" => "battery_single_particle")
    for (name, key) in PARTICLE_SCALARS
        params[name] = battery_number(netlist, block, key)
    end
    for (name, key) in PARTICLE_COUNTS
        count = battery_number(netlist, block, key)
        if !isinteger(count) || count < 2 || count >= typemax(Int)
            throw(UnsupportedBlock(block.path, "$key 값이 2 이상의 정수가 아님"))
        end
        params[name] = Int(count)
    end
    # 세 영역의 유효 확산계수 D_eff = D ε^b에서 Nuri는 지수 b 하나를 쓴다.
    exponent = battery_number(netlist, block, "BruggemanExponentAnode")
    if exponent != battery_number(netlist, block, "BruggemanExponentSeparator") ||
            exponent != battery_number(netlist, block, "BruggemanExponentCathode")
        throw(UnsupportedBlock(block.path, "세 영역의 Bruggeman 지수가 서로 다름"))
    end
    params["bruggeman_exponent"] = exponent
    for (name, key) in ("initial_soc" => "stateOfCharge", "initial_temperature_K" => "batteryTemperature")
        field = battery_field(netlist, block, key)
        if field.target != :on || field.priority != "High"
            throw(UnsupportedBlock(block.path, "$key 초깃값을 높은 우선순위로 지정한 전지만 옮김"))
        end
        if !isa(field.value, Float64) || !isfinite(field.value)
            throw(UnsupportedBlock(block.path, "$key 초깃값이 유한한 수가 아님"))
        end
        params[name] = field.value
    end
    concentration = "averageElectrolyteConcentration"
    initial = battery_field(netlist, block, concentration)
    if initial.target == :on && initial.priority == "High"
        params["initial_electrolyte_concentration_mol_m3"] = battery_number(netlist, block, concentration)
    elseif initial.target != :off
        throw(UnsupportedBlock(block.path, "평균 전해질 농도의 초기 조건을 옮길 수 없음"))
    end
    particle_ocv!(params, netlist, block)
    return params
end

include("battery_equivalent.jl")
include("battery_measurements.jl")

include("battery_table.jl")

const BATTERY_BLOCKS = Dict(
    TABLE_BATTERY_LIBRARY => table_battery_parameters,
    "batt_lib/Cells/Battery Equivalent Circuit" => equivalent_circuit_parameters,
    "batt_lib/Cells/Electrochemical/Battery Single Particle" => single_particle_parameters,
)
