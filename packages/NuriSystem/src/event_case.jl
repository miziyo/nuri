# 케이스 파일의 이벤트 블록 매개변수를 읽는다.

function direction_from_params(params, default)
    value = get(params, "direction", default)
    if value == "falling"
        return -1
    elseif value == "rising"
        return 1
    elseif value == "either"
        return 0
    end
    throw(ArgumentError("invalid event direction $value; use falling, rising or either"))
end

function abs_from_params(params)
    return Abs()
end

function switch_from_params(params)
    return Switch(required(params, "threshold"))
end

function toggle_from_params(params)
    return Toggle(; direction=direction_from_params(params, "falling"), initial=get(params, "initial", 0.0))
end

function hit_crossing_from_params(params)
    return HitCrossing(; direction=direction_from_params(params, "either"))
end

function limited_second_order_from_params(params)
    return LimitedSecondOrderIntegrator(required(params, "x0"), required(params, "v0");
        lower_limit=get(params, "lower_limit", 0.0), rest_speed=get(params, "rest_speed", 0.0))
end
