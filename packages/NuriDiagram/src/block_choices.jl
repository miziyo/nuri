# 키가 받는 값의 목록 (`choices`). 케이스를 읽는 표와 생성자의 검사 코드에 적힌 것만 쓰고, 찾지 못하면 비운다.

"""
    case_choice_table(constructor, key, keyword) -> NamedTuple 또는 nothing

케이스의 글을 생성자의 값으로 옮기는 표. 고르는 차례는 `NuriNetwork.network_component_from_params`와 같다.
"""
function case_choice_table(@nospecialize(constructor), key::Symbol, keyword::Symbol)
    N = NuriNetwork
    if keyword === :friction_model && constructor in (N.LimitedSlipDifferential, N.GearTransmission)
        # 온도에 따른 마찰은 두 부품에 없다.
        return (none=:none, constant=:constant)
    end
    if key === :remanent_field_parameters
        return N.REMANENT_FIELD_PARAMETERS
    elseif constructor === N.SimpleGearVariableEfficiency && key === :thermal_port
        return N.GEAR_THERMAL_PORT_OPTIONS
    elseif keyword === :friction_model
        # 고리가 도는 하모닉 드라이브의 마찰만 유성 기어의 마찰이다.
        has_load_model = constructor === N.SimpleGear || (constructor === N.HarmonicDrive && key !== :friction_model_cs_rotate)
        return has_load_model ? N.GEAR_EFFICIENCY_MODELS : N.GEAR_FRICTION_MODELS
    elseif constructor in (N.RotationalMotionSensorAB, N.TranslationalMotionSensorPB) && key === :reference
        return N.MOTION_SENSOR_REFERENCES
    elseif constructor === N.RotationalInterfaceAB && key === :angle_based_port
        return N.ROTATIONAL_INTERFACE_PORTS
    elseif constructor === N.TranslationalInterfacePB && key === :position_based_port
        return N.TRANSLATIONAL_INTERFACE_PORTS
    elseif constructor === N.DogClutch && key === :shift_linkage_twomode
        return N.DOG_CLUTCH_LINKAGES
    elseif constructor === N.Synchronizer && key === :initial_state_locked
        return N.SYNCHRONIZER_INITIAL_STATES
    elseif constructor === N.DoubleSidedSynchronizer && key === :initial_state_locked
        return N.DOUBLE_SYNCHRONIZER_INITIAL_STATES
    elseif constructor in (N.Synchronizer, N.DoubleSidedSynchronizer) && key === :model
        return N.SYNCHRONIZER_DOG_MODELS
    elseif key === :hardstop_model && constructor === N.SimpleGear
        return N.HARD_STOP_MODELS
    elseif key === :model && constructor in (N.TranslationalHardStop, N.RotationalHardStop, N.TranslationalHardStopPB, N.RotationalHardStopAB)
        return N.HARD_STOP_MODELS
    elseif key === :transition_model
        return N.CLUTCH_TRANSITION_MODELS
    elseif constructor === N.DiscFrictionClutch && keyword === :unidirectional
        return N.CLUTCH_DIRECTIONALITIES
    end
    return nothing
end

# 표에서 생성자의 값에 맞는 케이스의 글.
function case_choice(table::NamedTuple, @nospecialize(value))
    for name in keys(table)
        if table[name] === value
            return String(name)
        end
    end
    return nothing
end

# 검사 코드에서 자동으로 찾지 못하는 키워드. `side_1_` 같은 머리말은 떼고 찾는다.
# 부품이 받지 않는 값은 시험 (test/catalog_tests.jl)이 잡는다.
const KEYWORD_CHOICES = Dict{Symbol, Vector{String}}(
    :switching_device => ["ideal", "mosfet", "igbt", "gto", "thyristor"],
    :snubber => ["none", "rc"],
    :hard_stop_model => ["smooth", "full_undamped", "full_damped"],
    :loss_spec => ["loss_coefficient", "haaland", "tabulated_darcy", "tabulated_euler"],
    :heat_spec => ["constant", "gnielinski", "tabulated_colburn", "tabulated_nusselt"],
    :flow_arrangement => ["counter", "parallel"],
    :source_type => ["swing", "series_impedance"],
    :winding => ["wye", "delta"],
    :zero_sequence => ["include", "exclude"],
    :stator_spec => ["dq0", "self_mutual"],
    :rotor_angle => ["d_axis", "q_axis"],
    :fluid => ["gas", "thermal_liquid", "moist_air", "two_phase", "isothermal_liquid"],
    :humidity_spec => ["relative_humidity", "specific_humidity", "mole_fraction", "humidity_ratio", "wet_bulb_temperature"],
    :moisture_trace_gas_source => ["none", "constant", "controlled"],
    :moisture_source_spec => ["water_vapor", "water_droplets"],
    :moisture_temperature_spec => ["atmospheric", "specified"],
    :trace_gas_temperature_spec => ["atmospheric", "specified"],
    :input => ["ps", "electrical"],
    :parameterization => ["impedance", "rise_fall"],
    :library_block => ["ideal_semiconductor_switch", "mosfet_ideal_switching", "n_channel_mosfet", "p_channel_mosfet",
        "igbt_ideal_switching", "thyristor_piecewise_linear", "gto"],
)

"키워드의 기본값 `default`가 든 손으로 적은 목록. 없으면 빈 목록이다."
function hand_choices(keyword::Symbol, default::Symbol)
    name = Symbol(replace(String(keyword), r"^side_[12]_" => ""))
    choices = get(KEYWORD_CHOICES, name, String[])
    if name === :switching_device && default === :mosfet
        # 스위치 고르기 블록에는 이상 스위치가 따로 없다.
        return ["mosfet", "igbt", "thyristor", "gto"]
    end
    return String(default) in choices ? choices : String[]
end

"""
    source_choices(cache, methods, name, default) -> Vector{String}

생성자의 검사 코드에서 키워드 `name`이 받는 기호의 목록을 찾는다. 읽는 꼴은 셋이다.

- `name ∉ (:a, :b)`와 `name in SET`
- `liquid_choice(name, :name, (:a, :b))`처럼 이름과 기호 목록을 함께 받는 부름
- `name === :a`로 비교한 기호를 모두 적은 오류 글 (`"name must be :a or :b"`)

본문에 없으면 `name`을 그대로 받는 함수의 본문도 본다.
"""
function source_choices(cache::SourceCache, methods::Vector{SourceMethod}, name::Symbol, default::Symbol)
    for method in methods
        choices = method_choices(cache, method, name, default, 3)
        if !isempty(choices)
            return choices
        end
    end
    return String[]
end

function method_choices(cache::SourceCache, method::SourceMethod, name::Symbol, default::Symbol, depth::Int)
    found = Symbol[]
    visit_calls(method.body) do call
        if isempty(found) && length(call.args) >= 3 && call.args[2] === name
            append!(found, listed_symbols(call.args[3:end], method.owner))
        end
    end
    if default in found
        return unique!([String(symbol) for symbol in found])
    end
    compared = compared_symbols(method.body, name)
    union!(compared, [default])
    if length(compared) > 1 && error_lists_all(method.body, compared)
        return [String(symbol) for symbol in compared]
    end
    return depth == 0 ? String[] : called_choices(cache, method, name, default, depth)
end

# 부름의 인자 가운데 기호의 목록 (`(:a, :b)`나 상수 이름).
function listed_symbols(arguments, owner::Module)
    for argument in arguments
        if argument isa Expr && argument.head != :tuple
            continue
        end
        value = source_value(argument, owner, Dict{Symbol, Any}())
        if value isa Union{Tuple, Vector, NamedTuple} && length(value) > 1 && all(item -> item isa Symbol, value)
            return Symbol[item for item in value]
        end
    end
    return Symbol[]
end

const COMPARISONS = (:(==), :(===), :(!=), :(!==), :≠, :≡)

# `name === :a`처럼 비교한 기호.
function compared_symbols(body, name::Symbol)
    symbols = Symbol[]
    visit_calls(body) do call
        if length(call.args) == 3 && call.args[1] in COMPARISONS && call.args[2] === name
            value = call.args[3]
            if value isa QuoteNode && value.value isa Symbol
                union!(symbols, [value.value])
            end
        end
    end
    return symbols
end

# 던지는 오류의 글 하나가 기호를 모두 적고 있는가.
function error_lists_all(body, symbols)
    is_listed = false
    visit_calls(body) do call
        if call.args[1] === :ArgumentError && length(call.args) == 2
            words = Set(split(literal_text(call.args[2]), r"[^A-Za-z0-9_]+"))
            is_listed = is_listed || all(symbol -> String(symbol) in words, symbols)
        end
    end
    return is_listed
end

literal_text(value) = value isa AbstractString ? String(value) :
                      value isa Expr && value.head == :string ? join(filter(part -> part isa AbstractString, value.args), " ") : ""

# `helper(…, name, …)`와 `helper(; name)`의 본문에서 찾는다.
function called_choices(cache::SourceCache, method::SourceMethod, name::Symbol, default::Symbol, depth::Int)
    choices = String[]
    visit_calls(method.body) do call
        if !isempty(choices)
            return nothing
        end
        positional = filter(part -> !(part isa Expr && part.head == :parameters), call.args[2:end])
        position = findfirst(==(name), positional)
        keyword = findfirst(expression -> passes_name(expression, name), keyword_expressions(call))
        if position === nothing && keyword === nothing
            return nothing
        end
        called = source_value(call.args[1], method.owner, Dict{Symbol, Any}())
        if !isa(called, Union{Type, Function}) || parentmodule(called) !== method.owner
            return nothing
        end
        callee = find_method(cache, called, length(positional))
        if callee === nothing || callee.call === method.call
            return nothing
        end
        inner_name = Symbol("")
        if position === nothing
            inner_name = argument_name(keyword_expressions(call)[keyword])
        else
            parameters = filter(part -> !(part isa Expr && part.head == :parameters), callee.call.args[2:end])
            if position <= length(parameters)
                inner_name = argument_name(parameters[position])
            end
        end
        append!(choices, method_choices(cache, callee, inner_name, default, depth - 1))
        return nothing
    end
    return choices
end

passes_name(expression, name::Symbol) =
    expression === name || (expression isa Expr && expression.head == :kw && expression.args[2] === name)
