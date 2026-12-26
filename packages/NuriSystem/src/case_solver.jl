# 블록 생성자 등록과 TOML 시스템 케이스 실행을 연결한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

import NuriCore

# 등록 설정만 공유하며, 수치 상태는 시뮬레이션 내부에서 관리한다.
const BLOCK_TYPES = Dict{String, Any}()
"""
    register_block_type!(name::String, constructor)

케이스 파일에서 사용할 블록 생성자를 등록한다.
같은 이름의 기존 등록을 덮어쓰고 `nothing`을 반환한다.

# 인자
- `name`: 케이스에서 참조할 블록 종류 이름.
- `constructor`: SI 단위의 매개변수 사전을 받아 `Block`을 만드는 함수.
"""
function register_block_type!(name::String, constructor)
    BLOCK_TYPES[name] = constructor
    return nothing
end

function required(params, key)
    if !haskey(params, key)
        block_name = get(params, "name", "?")
        throw(ArgumentError("block $block_name missing key $key"))
    end
    return params[key]
end

function endpoint(value)
    parts = split(value, ':')
    if length(parts) != 2
        throw(ArgumentError("invalid block port $value"))
    end
    port = tryparse(Int, parts[2])
    if isnothing(port)
        throw(ArgumentError("invalid block port $value"))
    end
    return (String(parts[1]), port)
end

function system_from_case(case::NuriCore.Case)
    system = BlockSystem()
    for params in get(case.params, "block", Any[])
        name = required(params, "name")
        kind = required(params, "type")
        if !haskey(BLOCK_TYPES, kind)
            throw(ArgumentError("block $name unknown type $kind; available types: $(join(sort!(collect(keys(BLOCK_TYPES))), ", "))"))
        end
        add_block!(system, name, BLOCK_TYPES[kind](params))
    end
    for connection in get(case.params, "connection", Any[])
        connect!(system, endpoint(connection["from"]), endpoint(connection["to"]))
    end
    return system
end

function run_system_case(case::NuriCore.Case)
    system = system_from_case(case)
    simulation = case.params["simulation"]
    method = simulation_method(simulation)
    return simulate(system, method; t_end=simulation["t_end"], n_steps=simulation["n_steps"],
        steady_start=boolean_option(simulation, "steady_start"))
end

function simulation_method(simulation)
    name = simulation["method"]
    if name == "bdf" || name == "ndf"
        method = name == "bdf" ? BDF : NDF
        return method(; order=get(simulation, "order", 5),
            variable_order=get(simulation, "variable_order", true),
            relative_tolerance=get(simulation, "relative_tolerance", 1e-6),
            absolute_tolerance=get(simulation, "absolute_tolerance", 1e-9),
            maximum_step_s=get(simulation, "maximum_step", Inf),
            auto_scale_absolute_tolerance=auto_scale_option(simulation))
    end
    key = Symbol(name)
    methods = (euler=Euler(), heun=Heun(), rk4=RK4())
    if name != "dopri5" && !haskey(methods, key)
        throw(ArgumentError("unknown method $name; available methods: euler, heun, rk4, bdf, ndf, dopri5"))
    end
    for option in ("order", "variable_order")
        if haskey(simulation, option)
            throw(ArgumentError("simulation key $option is only for methods bdf and ndf"))
        end
    end
    if name == "dopri5"
        return DormandPrince(;
            relative_tolerance=get(simulation, "relative_tolerance", 1e-6),
            absolute_tolerance=get(simulation, "absolute_tolerance", 1e-9),
            maximum_step_s=get(simulation, "maximum_step", Inf),
            auto_scale_absolute_tolerance=auto_scale_option(simulation))
    end
    for option in ("relative_tolerance", "absolute_tolerance", "maximum_step", "auto_scale_absolute_tolerance")
        if haskey(simulation, option)
            throw(ArgumentError("simulation key $option is only for methods bdf, ndf and dopri5"))
        end
    end
    return methods[key]
end

auto_scale_option(simulation) = boolean_option(simulation, "auto_scale_absolute_tolerance")

# [simulation]의 논리값 키를 읽는다. 기본값은 false다.
function boolean_option(simulation, key)
    value = get(simulation, key, false)
    if !isa(value, Bool)
        throw(ArgumentError("simulation key $key must be true or false"))
    end
    return value
end

function system_summary(result)
    lines = ["Blocks: $(length(result.names))", "Final time [s]: $(result.t[end])"]
    for name in result.names
        for port in axes(result.outputs[name], 1)
            push!(lines, "$name:$port = $(result.outputs[name][port, end])")
        end
    end
    if !isempty(result.events)
        push!(lines, "events = $(length(result.events))")
    end
    return join(lines, "\n")
end

function constant_from_params(params)
    return Constant(required(params, "value"))
end

function step_from_params(params)
    return Step(required(params, "t_step"), required(params, "before"), required(params, "after");
        zero_crossing=get(params, "zero_crossing", false))
end

function gain_from_params(params)
    return Gain(required(params, "k"))
end

function sum_from_params(params)
    return Sum(required(params, "signs"))
end

function product_from_params(params)
    return Product(required(params, "inputs"))
end

function integrator_from_params(params)
    saturation_spec = get(params, "saturation_spec", "None")
    reset = reset_from_params(params)
    initial_condition = initial_condition_from_params(params)
    if saturation_spec == "None" && reset == :none && initial_condition == :internal
        return Integrator(required(params, "x0"))
    end
    if saturation_spec ∉ ("None", "Upper", "Lower", "Both")
        throw(ArgumentError("invalid integrator saturation_spec: $saturation_spec"))
    end
    upper = saturation_spec in ("Upper", "Both") ? required(params, "xu") : Inf
    lower = saturation_spec in ("Lower", "Both") ? required(params, "xl") : -Inf
    return LimitedIntegrator(; x0=get(params, "x0", 0), upper, lower, reset, initial_condition)
end

function __init__()
    register_block_type!("constant", constant_from_params)
    register_block_type!("step", step_from_params)
    register_block_type!("gain", gain_from_params)
    register_block_type!("sum", sum_from_params)
    register_block_type!("product", product_from_params)
    register_block_type!("integrator", integrator_from_params)
    register_block_type!("abs", abs_from_params)
    register_block_type!("switch", switch_from_params)
    register_block_type!("toggle", toggle_from_params)
    register_block_type!("hit_crossing", hit_crossing_from_params)
    register_block_type!("ramp", ramp_from_params)
    register_block_type!("sine_wave", sine_wave_from_params)
    register_block_type!("bias", params -> Bias(required(params, "bias")))
    register_block_type!("divide", params -> Divide())
    register_block_type!("math_function", math_function_from_params)
    register_block_type!("signal_specification", params -> SignalSpecification())
    register_block_type!("terminator", params -> Terminator())
    register_block_type!("transfer_function", transfer_function_from_params)
    register_block_type!("counter", counter_from_params)
    register_block_type!("random_number", random_number_from_params)
    register_block_type!("uniform_random_number", uniform_random_number_from_params)
    register_block_type!("repeating_sequence", repeating_sequence_from_params)
    register_block_type!("sample_hold", params -> AsynchronousSampleHold(; initial_output=get(params, "Y0", 0)))
    register_block_type!("state_space", state_space_from_params)
    register_block_type!("discrete_state_space", discrete_state_space_from_params)
    register_block_type!("relay", params -> HysteresisRelay(; on_threshold=required(params, "on_threshold"),
        off_threshold=required(params, "off_threshold"), on_value=get(params, "on_value", 1),
        off_value=get(params, "off_value", 0), initially_on=get(params, "initially_on", false)))
    register_block_type!("concatenate", params -> Concatenate(;
        first_size=get(params, "first_size", (1, 1)), second_size=get(params, "second_size", (1, 1)),
        columns=get(params, "catColumns", false)))
    register_block_type!("dot_product", params -> DotProduct(; width=get(params, "width", 3)))
    register_block_type!("sum_of_elements", params -> SumOfElements(;
        size=get(params, "size", (3, 1)), all=get(params, "sumAll", false)))
    register_block_type!("selector", params -> Selector(; width=get(params, "width", 1), indices=get(params, "ix", [1])))
    register_block_type!("measurement_selector_ma", params -> MeasurementSelectorMA(;
        moisture_spec=get(params, "moisture_spec", "relative_humidity"),
        trace_gas_spec=get(params, "trace_gas_spec", "mass_fraction")))
    register_block_type!("three_element_demux", params -> ThreeElementDemux())
    register_block_type!("vector_norm", params -> VectorNorm(; width=get(params, "width", 3)))
    register_block_type!("sign", params -> Sign())
    register_block_type!("max", params -> Max(; zero_crossing=get(params, "ZeroCross", true)))
    register_block_type!("min", params -> Min(; zero_crossing=get(params, "ZeroCross", true)))
    register_block_type!("saturation", params -> bounded_signal_from_params(Saturation, params))
    register_block_type!("dead_zone", params -> bounded_signal_from_params(DeadZone, params))
    register_block_type!("ps_switch", threshold_switch_from_params)
    register_block_type!("floor", params -> RoundingFunction(:floor; zero_crossing=get(params, "zero_crossing", true)))
    register_block_type!("ceil", params -> RoundingFunction(:ceil; zero_crossing=get(params, "zero_crossing", true)))
    register_block_type!("round", params -> RoundingFunction(:round; zero_crossing=get(params, "zero_crossing", true)))
    register_block_type!("fix", params -> RoundingFunction(:fix; zero_crossing=get(params, "zero_crossing", true)))
    register_block_type!("ps_lookup_table_1d", params -> lookup_table_from_params(params, ("x",)))
    register_block_type!("ps_lookup_table_2d", params -> lookup_table_from_params(params, ("x1", "x2")))
    register_block_type!("ps_lookup_table_3d", params -> lookup_table_from_params(params, ("x1", "x2", "x3")))
    register_block_type!("ps_lookup_table_4d", params -> lookup_table_from_params(params, ("x1", "x2", "x3", "x4")))
    register_block_type!("ps_scattered_lookup_table_2d",
        params -> scattered_lookup_table_from_params(params, ("x1", "x2")))
    register_block_type!("ps_scattered_lookup_table_3d",
        params -> scattered_lookup_table_from_params(params, ("x1", "x2", "x3")))
    register_block_type!("limited_second_order_integrator", limited_second_order_from_params)
    register_block_type!("constant_delay", params -> ConstantDelay(;
        delay_s=get(params, "DelayTime", 1), input_history=get(params, "InputHistory", 0)))
    register_block_type!("variable_delay", params -> VariableDelay(;
        maximum_delay_s=get(params, "MaxDelayTime", 10)))
    register_block_type!("constant_offset_estimator", params -> ConstantOffsetEstimator(;
        f0_Hz=get(params, "f0", 60)))
    register_block_type!("rms_estimator", params -> RMSEstimator(; f0_Hz=get(params, "f0", 60)))
    register_block_type!("harmonic_amplitude_phase_estimator", params -> HarmonicAmplitudePhaseEstimator(;
        f0_Hz=get(params, "f0", 60), harmonic=get(params, "n", 1), amplitude_minimum=get(params, "amplMin", 0.001)))
    register_block_type!("harmonic_real_imaginary_estimator", params -> HarmonicRealImaginaryEstimator(;
        f0_Hz=get(params, "f0", 60), harmonic=get(params, "n", 1)))
    register_block_type!("rope_pendulum", rope_pendulum_from_params)
    register_block_type!("thermal_network", thermal_network_from_params)
    NuriCore.register_solver!("system", run_system_case; summary=system_summary)
end
