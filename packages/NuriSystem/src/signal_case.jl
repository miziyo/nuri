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
        y0=get(params, "y0", 0), initial_input=get(params, "u0", 0))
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

function state_space_from_params(params)
    A = signal_matrix_from_rows(required(params, "A"), "A")
    E = haskey(params, "E") ? signal_matrix_from_rows(params["E"], "E") : I
    return StateSpace(A, required(params, "B"), required(params, "C"), required(params, "D");
        E, x0=get(params, "x0", nothing))
end

function bounded_signal_from_params(block_type, params)
    return block_type(; upper=get(params, "upper_limit", 0.5), lower=get(params, "lower_limit", -0.5),
        zero_crossing=get(params, "ZeroCross", true))
end

function threshold_switch_from_params(params)
    return ThresholdSwitch(; threshold=get(params, "Threshold", 0.5),
        zero_crossing=get(params, "ZeroCross", true))
end
