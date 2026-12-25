# 케이스 파일의 습공기 부품을 혼합 습공기 부품으로 만든다.
#
# 부품 이름 (`pipe_ma` 등)은 같다. 다음 가운데 하나가 있으면 그 회로망의 모든 습공기 부품을 혼합 부품으로 만든다:
# 미량 기체나 물방울을 켠 물성 블록, 미량 기체·물방울 입력이나 출력을 켠 부품, `moist_air_mixture` 포트가 있는 식 부품.
# 그렇지 않으면 혼합 습공기에만 있는 키는 쓰지 않는다 (Simscape도 미량 기체 모델이 none이고 물방울을 끄면 그 값을 쓰지 않는다).

const MIXTURE_VOLUME_KEYS = (; time_constant_evap=:evaporation_time_constant_s,
    fraction_entrained=:fraction_entrained, trace_gas_spec=:trace_gas_spec, trace_gas_init=:initial_trace_gas,
    r_d_init=:initial_droplets)

# 부품 이름마다 혼합 습공기에만 있는 케이스 키와 키워드.
const MIXTURE_ONLY_KEYS = Dict{String, NamedTuple}(
    "moist_air_properties_ma" => (; trace_gas_model=:trace_gas_model, enable_droplets=:enable_droplets,
        R_g=:trace_gas_constant_J_kgK, h_g_TLU=:trace_gas_enthalpy_J_kg, mu_g_TLU=:trace_gas_viscosity_Pa_s,
        k_g_TLU=:trace_gas_conductivity_W_mK, D_g=:trace_gas_diffusivity_m2_s),
    "reservoir_ma" => (; trace_gas_spec=:trace_gas_spec, trace_gas=:trace_gas_value,
        trace_gas_input=:trace_gas_input, reservoir_r_d=:droplet_ratio, water_droplets_input=:droplet_input),
    "constant_volume_chamber_ma" => MIXTURE_VOLUME_KEYS,
    "pipe_ma" => MIXTURE_VOLUME_KEYS,
    "translational_mechanical_converter_ma" => MIXTURE_VOLUME_KEYS,
    "rotational_mechanical_converter_ma" => MIXTURE_VOLUME_KEYS,
    "flow_rate_sensor_ma" => (; gas_flow_measure=:trace_gas_flow, droplets_flow_measure=:droplet_flow),
    "moisture_separator_ma" => (; fraction_droplets_removed=:fraction_droplets_removed))

# 혼합 부품을 만들 수 있는 케이스 부품 이름.
const MIXTURE_COMPONENT_KINDS = ("moist_air_properties_ma", "reservoir_ma", "cap_ma", "infinite_flow_resistance_ma",
    "flow_resistance_ma", "local_restriction_ma", "constant_volume_chamber_ma", "pipe_ma",
    "translational_mechanical_converter_ma", "rotational_mechanical_converter_ma", "moisture_source_ma",
    "trace_gas_source_ma", "pressure_temperature_sensor_ma", "flow_rate_sensor_ma", "moisture_trace_gas_sensor_ma",
    "thermodynamic_properties_sensor_ma", "transport_properties_sensor_ma", "pressure_source_ma",
    "flow_rate_source_ma", "moisture_separator_ma")

# 켜면 혼합 습공기가 필요한 키.
const MIXTURE_SWITCH_KEYS = ("enable_droplets", "trace_gas_input", "water_droplets_input", "gas_flow_measure",
    "droplets_flow_measure")

"부품 하나의 케이스 값이 혼합 습공기를 켜는가."
function requests_moist_air_mixture(params)
    if get(params, "type", "") == "equation_component"
        return any(port -> port isa String && endswith(port, "moist_air_mixture"), get(params, "ports", []))
    end
    if get(params, "type", "") ∉ MIXTURE_COMPONENT_KINDS
        return false
    end
    if get(params, "trace_gas_model", "none") != "none"
        return true
    end
    return any(key -> isequal(get(params, key, false), true), MIXTURE_SWITCH_KEYS)
end

# 혼합 습공기를 켜지 않은 회로망의 부품: 혼합 습공기에만 있는 키를 뺀다.
function without_mixture_keys(params)
    only_mixture = get(MIXTURE_ONLY_KEYS, get(params, "type", ""), (;))
    if isempty(only_mixture)
        return params
    end
    return filter(entry -> !haskey(only_mixture, Symbol(first(entry))), params)
end

"케이스 부품 이름 kind의 키와 키워드 (혼합 습공기에만 있는 키 포함)."
moist_air_case_keys(kind) =
    merge(getproperty(NETWORK_COMPONENT_TYPES, Symbol(kind))[2], get(MIXTURE_ONLY_KEYS, kind, (;)))

"""
    mixture_component_from_params(params)

케이스 값에서 혼합 습공기 부품을 만든다. 습공기 부품의 문자열 값은 모두 고르는 값이라서 Symbol로 바꾼다.
"""
function mixture_component_from_params(params)
    kind = NuriSystem.required(params, "type")
    mapping = moist_air_case_keys(kind)
    validate_case_keys(params, (:name, :type, :nodes, keys(mapping)...))
    keywords = [keyword => (params[String(key)] isa String ? Symbol(params[String(key)]) : params[String(key)])
        for (key, keyword) in pairs(mapping) if haskey(params, String(key))]
    constructor = getproperty(NETWORK_COMPONENT_TYPES, Symbol(kind))[1]
    if constructor === MoistAirPropertiesMA
        return MoistAirMixturePropertiesMA(; keywords...)
    end
    return mixture_component(constructor; keywords...)
end
