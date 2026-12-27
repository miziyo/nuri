# 부품이 받는 값의 목록: 케이스 키마다 기본값, 단위, 고를 수 있는 값.
# 기본값은 사용자가 케이스 파일에 적는 꼴이다. 생성자의 기호와 표는 글과 배열로 옮긴다.

# 이보다 수가 많은 표 (물성 표)는 기본값을 적지 않고 비워 둔다.
const MAXIMUM_TABLE_SIZE = 200

# `system_level_heat_exchanger_*`는 두 쪽의 키워드를 이름을 만들어 넘기므로 서명을 따라갈 수 없다.
function system_level_defaults(volumes_m3, pressure_drops_Pa)
    defaults = Dict{Symbol, Any}(:area_A1_m2 => 0.01, :area_B1_m2 => 0.01, :area_A2_m2 => 0.01, :area_B2_m2 => 0.01,
        :flow_arrangement => :counter, :heat_nominal_W => 1000, :T_out_nominal_1_K => nothing, :laminar_nusselt => 3.66, :blend_exponent => 2.5, :T_in_nominal_1_K => 333.15, :T_in_nominal_2_K => 293.15)
    for side in 1:2
        defaults[Symbol("mdot_nominal_$(side)_kg_s")] = 0.1
        defaults[Symbol("p_in_nominal_$(side)_Pa")] = 101325
        defaults[Symbol("delta_p_nominal_$(side)_Pa")] = pressure_drops_Pa[side]
        defaults[Symbol("volume_$(side)_m3")] = volumes_m3[side]
        defaults[Symbol("p_init_$(side)_Pa")] = 101325
        defaults[Symbol("T_init_$(side)_K")] = 293.15
        defaults[Symbol("a_$side")] = 0.023
        defaults[Symbol("b_$side")] = 0.8
        defaults[Symbol("c_$side")] = 0.33
    end
    return defaults
end

# 서명에서 읽을 수 없는 기본값. 시험이 이 값으로 부품을 만들어 본다.
const HAND_DEFAULTS = Dict{String, Dict{Symbol, Any}}(
    "system_level_heat_exchanger_g_g" => system_level_defaults((0.1, 0.1), (1000, 1000)),
    "system_level_heat_exchanger_tl_g" => system_level_defaults((0.001, 0.1), (10_000, 1000)),
    "system_level_heat_exchanger_tl_tl" => system_level_defaults((0.001, 0.001), (10_000, 10_000)),
    "specific_dissipation_heat_exchanger_g" => Dict{Symbol, Any}(:threshold_mass_flow_kg_s => 1e-6),
    "specific_dissipation_heat_exchanger_g_g" => Dict{Symbol, Any}(:threshold_mass_flow_kg_s => 1e-6),
    "specific_dissipation_heat_exchanger_g_tl" => Dict{Symbol, Any}(:threshold_mass_flow_kg_s => 1e-6),
    "specific_dissipation_heat_exchanger_tl" => Dict{Symbol, Any}(:threshold_mass_flow_kg_s => 1e-3),
    "specific_dissipation_heat_exchanger_tl_tl" => Dict{Symbol, Any}(:threshold_mass_flow_kg_s => 1e-3),
    # 처음 고른 이상 스위치가 받지 않는 키다. 다른 소자를 고를 때만 적는다.
    "semiconductor_switch_selector" => Dict{Symbol, Any}(:forward_voltage_V => nothing, :turn_off_threshold_V => nothing,
        :holding_current_A => nothing),
    # 케이스를 읽는 함수가 이 두 키의 참/거짓을 받지 않으므로 기본값 (false)을 적을 수 없다.
    "fluids_pipe_il" => Dict{Symbol, Any}(:elevation_input => nothing, :gravity_input => nothing),
)

# 케이스를 읽는 함수 (`network_component_from_params`)가 직접 다루는 키의 기본값.
const CASE_READER_DEFAULTS = Dict{Symbol, Any}(
    :mu_visc => (0.0, 0.0), :directional_gear_viscous => (0.0, 0.0), :enable_backlash => false,
    :thermal_mass_J_K => 50, :initial_temperature_K => 300,
)

# 꼭 적어야 하는 값이 있는 부품을 새로 놓을 때 쓸 값. 열 액체는 examples/system/thermal_liquid_basic.toml의 물성이다.
const INITIAL_VALUES = Dict{String, Dict{String, Any}}(
    # 저항 부하에서 전환을 확인할 때 쓰는 예제 값이다.
    "event_igbt" => Dict{String, Any}("current_A" => [0.0, 10.0, 50.0], "voltage_V" => [0.0, 1.0, 1.4],
        "threshold_V" => 6.0, "off_conductance_S" => 1e-5, "miller_resistance_Ohm" => 0.1,
        "turn_on_delay_s" => 1e-7, "rise_time_s" => 4e-7, "turn_off_delay_s" => 2e-7,
        "fall_time_s" => 6e-7, "measurement_voltage_V" => 120.0),
    "recovery_diode" => Dict{String, Any}("currents_A" => [1.0, 10.0], "voltages_V" => [0.64, 0.94],
        "series_resistance_Ohm" => 0.02, "junction_capacitance_F" => 8e-10, "forward_A" => 5.0,
        "peak_A" => -3.0, "slope_A_s" => -6e7, "recovery_s" => 1.15e-7),
    "equation_component" => Dict{String, Any}("ports" => ["u: signal_in", "y: signal_out"], "equations" => ["y == 2 * u"]),
    "thermal_liquid_settings_tl" => Dict{String, Any}(
        "T_TLU" => [250.0, 350.0, 450.0],
        "p_TLU" => [1.0e5, 1.5e6, 5.0e7],
        "rho_TLU" => [[905.0, 906.0, 930.0], [840.0, 841.5, 870.0], [775.0, 777.0, 810.0]],
        "beta_TLU" => [[1800000000.0, 1850000000.0, 2600000000.0], [1500000000.0, 1550000000.0, 2300000000.0], [1200000000.0, 1250000000.0, 2000000000.0]],
        "alpha_TLU" => [[0.00068, 0.00067, 0.00055], [0.00074, 0.00073, 0.0006], [0.00082, 0.00081, 0.00066]],
        "u_TLU" => [[-90000.0, -90500.0, -100000.0], [105000.0, 104000.0, 92000.0], [310000.0, 309000.0, 296000.0]],
        "cp_TLU" => [[1900.0, 1898.0, 1880.0], [2050.0, 2048.0, 2030.0], [2220.0, 2218.0, 2200.0]],
        "nu_TLU" => [[0.0002, 0.000205, 0.0003], [1.2e-05, 1.22e-05, 1.6e-05], [2.5e-06, 2.55e-06, 3.2e-06]],
        "k_TLU" => [[0.14, 0.141, 0.15], [0.132, 0.133, 0.142], [0.124, 0.125, 0.134]],
    ),
)

# 키워드 이름에 단위가 없지만 뜻이 정해진 키.
const KEYWORD_UNITS = Dict{Symbol, String}(:mu_visc => "N·m·s/rad", :directional_gear_viscous => "N·m·s/rad")

# 쪽 앞말 키를 나눠 받는 케이스 함수의 안쪽 생성자.
const SIDE_CASE_CONSTRUCTORS = Dict{String, Any}("heat_exchanger_tl_ma" => NuriNetwork.HeatExchangerTLMA,
    "condenser_evaporator_2p_g" => NuriNetwork.CondenserEvaporator2PG,
    "condenser_evaporator_tl_2p" => NuriNetwork.CondenserEvaporatorTL2P,
    "condenser_evaporator_2p_ma" => NuriNetwork.CondenserEvaporator2PMA,
    "plate_condenser_evaporator_tl_2p" => NuriNetwork.PlateCondenserEvaporatorTL2P)

"""
    component_values(cache, type, part) -> Vector{JsonRecord}

부품이 케이스에서 받는 키마다 `key`, `default`, `unit`, `text`, `required`, `choices` (필요하면 `initial`).
"""
function component_values(cache::SourceCache, type::String, part::NuriOperations.PartModel)
    constructor = part.constructor
    defaults = keyword_defaults(cache, constructor)
    if constructor === NuriNetwork.SimpleGear
        # 백래시를 켜면 다른 생성자가 나머지 키를 받는다.
        backlash = keyword_defaults(cache, NuriNetwork.SimpleGearBacklash)
        merge!(defaults.values, merge(backlash.values, defaults.values))
        append!(defaults.methods, backlash.methods)
    end
    if haskey(SIDE_CASE_CONSTRUCTORS, type)
        # 케이스를 읽는 함수가 쪽 앞말 (`tl_`, `ma_`, `tp_`, `g_`)이 없는 키를 그대로 이 생성자에 넘긴다.
        exchanger = keyword_defaults(cache, SIDE_CASE_CONSTRUCTORS[type])
        merge!(defaults.values, exchanger.values)
        append!(defaults.methods, exchanger.methods)
    end
    merge!(defaults.values, get(HAND_DEFAULTS, type, Dict{Symbol, Any}()))
    initial_values = get(INITIAL_VALUES, type, Dict{String, Any}())
    values = JsonRecord[]
    for (position, key) in enumerate(fieldnames(typeof(part.mapping)))
        keyword = getfield(part.mapping, position)
        push!(values, component_value(cache, constructor, defaults, key, keyword, initial_values))
    end
    return values
end

function component_value(cache::SourceCache, @nospecialize(constructor), defaults::KeywordDefaults, key::Symbol, keyword::Symbol, initial_values)
    default = get(defaults.values, keyword, UNKNOWN_VALUE)
    if default === UNKNOWN_VALUE
        default = get(CASE_READER_DEFAULTS, keyword, nothing)
    end
    choices = String[]
    table = case_choice_table(constructor, key, keyword)
    if table !== nothing
        choices = String[String(name) for name in keys(table)]
        default = case_choice(table, default)
    elseif default isa Symbol
        choices = source_choices(cache, defaults.methods, keyword, default)
        if isempty(choices)
            choices = hand_choices(keyword, default)
        end
    end
    unit = get(KEYWORD_UNITS, keyword, keyword_unit(keyword))
    is_required = keyword in defaults.required
    return value_record(String(key), case_form(default), unit, "", is_required, choices, get(initial_values, String(key), nothing))
end

function value_record(key::String, @nospecialize(default), unit::String, text::String, is_required::Bool, choices::Vector{String}, @nospecialize(initial))
    found = record("key" => key, "default" => default, "unit" => unit, "text" => text, "required" => is_required, "choices" => choices)
    if is_required
        push!(found, "initial" => initial)
    end
    return found
end

"""
    case_form(value)

생성자의 값을 케이스 파일에 적는 꼴로 옮긴다: 기호는 글, 튜플은 배열, 행렬은 행의 배열.
케이스에 적을 수 없는 값 (3차원 표, 다른 부품)과 아주 큰 표는 `nothing`이다.
"""
function case_form(@nospecialize(value))
    if value isa Symbol
        return String(value)
    elseif value isa Union{Bool, Int, Float64, String, Nothing}
        return value
    elseif value isa Real
        return Float64(value)
    elseif value isa AbstractMatrix
        return table_form(Any[Any[value[row, column] for column in axes(value, 2)] for row in axes(value, 1)])
    elseif value isa Union{Tuple, AbstractVector}
        return table_form(Any[item for item in value])
    end
    return nothing
end

function table_form(items::Vector{Any})
    converted = Any[case_form(item) for item in items]
    if any(item -> item === nothing, converted) || number_count(converted) > MAXIMUM_TABLE_SIZE
        return nothing
    end
    return converted
end

number_count(@nospecialize(value)) = value isa AbstractVector ? sum(number_count, value; init=0) : 1
