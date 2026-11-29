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
    return Abs(; zero_crossing=get(params, "zero_crossing", false))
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

function rope_pendulum_from_params(params)
    # 생략한 키는 생성자의 기본값을 쓴다.
    mapping = (mass=:mass_kg, damping=:damping_kg_s, length=:length_m, gravity=:gravity_m_s2,
        angle0=:angle0_rad, rate0=:rate0_rad_s, kick_factor=:kick_factor,
        kick_amplitude=:kick_amplitude_rad)
    allowed = (:name, :type, keys(mapping)...)
    keywords = Pair{Symbol, Any}[]
    for name in sort!(collect(keys(params)))
        key = Symbol(name)
        if key ∉ allowed
            throw(ArgumentError("unknown parameter $name; available: $(join(allowed, ", "))"))
        end
        if haskey(mapping, key)
            push!(keywords, mapping[key] => params[name])
        end
    end
    return RopePendulum(; keywords...)
end
