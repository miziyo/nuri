# 물리 신호의 TOML 키를 블록 생성자 인자로 옮긴다.

function ramp_from_params(params)
    return Ramp(; slope=get(params, "slope", 1), start_time_s=get(params, "start_time", 0),
        initial_output=get(params, "initial_output", 0), zero_crossing=get(params, "ZeroCross", true))
end

function sine_wave_from_params(params)
    return SineWave(; amplitude=get(params, "amplitude", 1), bias=get(params, "bias", 0),
        frequency_Hz=get(params, "frequency_SI", nothing),
        angular_frequency_rad_s=get(params, "frequency_angular", nothing), phase_rad=get(params, "phase", 0))
end

function math_function_from_params(params)
    return MathFunction(Symbol(required(params, "fcn_choice")); exponent=get(params, "v", 1))
end

function transfer_function_from_params(params)
    return TransferFunction(; type=Symbol(get(params, "transfer_function_type", "lag")),
        T=get(params, "T", 1), T1=get(params, "T1", 2), T2=get(params, "T2", 1),
        y0=get(params, "y0", 0), initial_input=get(params, "u0", nothing),
        reset=reset_from_params(params), initial_condition=initial_condition_from_params(params))
end

function signal_option_from_params(params, key, default, allowed)
    value = get(params, key, default)
    if value ∉ allowed
        throw(ArgumentError("invalid $key: $value"))
    end
    return Symbol(lowercase(value))
end

function reset_from_params(params)
    return signal_option_from_params(params, "reset_method", "None", ("None", "Rising", "Falling", "Either"))
end

function initial_condition_from_params(params)
    return signal_option_from_params(params, "initial_condition_spec", "Internal", ("Internal", "External"))
end

function sample_time_from_params(params)
    value = get(params, "sample_time", 1)
    if value isa Real
        return value, 0
    elseif value isa AbstractVector && length(value) == 2
        return value[1], value[2]
    end
    throw(ArgumentError("sample_time must be a number or an array [period, offset]"))
end

function counter_from_params(params)
    sample_time_s, offset_s = sample_time_from_params(params)
    return Counter(; sample_time_s, offset_s, initial_count=get(params, "init_val", 0),
        reset_count=get(params, "reset_val", 0), maximum_count=get(params, "max_val", 2^31-1))
end

function random_number_from_params(params)
    sample_time_s, offset_s = sample_time_from_params(params)
    return RandomNumber(; sample_time_s, offset_s, mean=get(params, "mean", 0),
        variance=get(params, "variance", 1), seed=get(params, "initial_seed", 0))
end

function uniform_random_number_from_params(params)
    sample_time_s, offset_s = sample_time_from_params(params)
    return UniformRandomNumber(; sample_time_s, offset_s, minimum=get(params, "minimum", 0),
        maximum=get(params, "maximum", 1), seed=get(params, "initial_seed", 0))
end

function repeating_sequence_from_params(params)
    signal_type = signal_option_from_params(params, "sig_type", "Discontinuous", ("Discontinuous", "Continuous"))
    return RepeatingSequence(; signal_type, initial_output=get(params, "y_init", 0),
        offset_s=get(params, "offset", 0), durations_s=get(params, "durations", [1, 1]),
        start_values=get(params, "y_start", [0, 2]), end_values=get(params, "y_end", [1, 1]))
end

function signal_matrix_from_rows(rows, name)
    if !isa(rows, AbstractVector) || !all(row -> row isa AbstractVector, rows)
        throw(ArgumentError("StateSpace $name must be an array of rows"))
    end
    if isempty(rows)
        return zeros(0, 0)
    end
    column_count = length(first(rows))
    if !all(row -> length(row) == column_count, rows)
        throw(ArgumentError("StateSpace $name rows must have the same length"))
    end
    return [rows[row][column] for row in eachindex(rows), column in 1:column_count]
end

function state_space_io_from_params(params, name)
    value = required(params, name)
    if value isa AbstractVector && any(row -> row isa AbstractVector, value)
        return signal_matrix_from_rows(value, name)
    end
    if value isa Real && name != "D"
        # 스칼라 B/C는 한 상태의 단일 입력/출력 벡터로 읽는다.
        return [value]
    end
    return value
end

function state_space_from_params(params)
    A = signal_matrix_from_rows(required(params, "A"), "A")
    E = haskey(params, "E") ? signal_matrix_from_rows(params["E"], "E") : I
    B = state_space_io_from_params(params, "B")
    C = state_space_io_from_params(params, "C")
    D = state_space_io_from_params(params, "D")
    return StateSpace(A, B, C, D; E, x0=get(params, "x0", nothing))
end

# A를 주지 않으면 상태가 없는 표본 유지 블록이다.
function discrete_state_space_from_params(params)
    D = signal_matrix_from_rows(required(params, "D"), "D")
    if haskey(params, "A")
        A = signal_matrix_from_rows(params["A"], "A")
        B = signal_matrix_from_rows(required(params, "B"), "B")
        C = signal_matrix_from_rows(required(params, "C"), "C")
    else
        A, B, C = zeros(0, 0), zeros(0, size(D, 2)), zeros(size(D, 1), 0)
    end
    return DiscreteStateSpace(A, B, C, D; sample_time_s=required(params, "sample_time"),
        x0=Float64.(get(params, "x0", zeros(size(A, 1)))),
        record_current_sample=get(params, "record_current_sample", false))
end

function bounded_signal_from_params(block_type, params)
    return block_type(; upper=get(params, "upper_limit", 0.5), lower=get(params, "lower_limit", -0.5),
        zero_crossing=get(params, "ZeroCross", true))
end

function threshold_switch_from_params(params)
    return ThresholdSwitch(; threshold=get(params, "Threshold", 0.5),
        zero_crossing=get(params, "ZeroCross", true))
end

function lookup_table_from_params(params, grid_keys)
    grids = map(key -> required(params, key), grid_keys)
    if !all(grid -> grid isa AbstractVector, grids)
        throw(ArgumentError("lookup table grids must be arrays"))
    end
    interpolation = signal_option_from_params(params, "interp_method", "linear", ("linear", "smooth"))
    extrapolation = signal_option_from_params(params, "extrap_method", "linear", ("linear", "nearest", "error"))
    values = Array{Float64}(undef, map(length, grids))
    read_lookup_table_axis!(values, required(params, "f"), ())
    return LookupTable(grids, values; interpolation, extrapolation)
end

function scattered_lookup_table_from_params(params, coordinate_keys)
    if length(coordinate_keys) == 2 && haskey(params, "x3")
        throw(ArgumentError("x3 is not allowed for a two-dimensional scattered lookup table"))
    end
    coordinates = map(key -> required(params, key), coordinate_keys)
    extrapolation = signal_option_from_params(params, "extrap_method", "linear", ("linear", "nearest"))
    return ScatteredLookupTable(coordinates, required(params, "f"); extrapolation)
end

# TOML에서 바깥 배열부터 각 축의 첨자 순서대로 읽는다.
function read_lookup_table_axis!(values, entries, indices)
    axis = length(indices) + 1
    if !isa(entries, AbstractVector) || length(entries) != size(values, axis)
        throw(ArgumentError("lookup table f must match the grid length on axis $axis"))
    end
    for (i, entry) in enumerate(entries)
        entry_indices = (indices..., i)
        if axis == ndims(values)
            values[entry_indices...] = lookup_finite_value(entry)
        else
            read_lookup_table_axis!(values, entry, entry_indices)
        end
    end
    return nothing
end
