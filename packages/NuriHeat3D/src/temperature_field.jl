# 푼 온도를 다른 해석 (열응력)에 넘긴다.

"""
    temperature_field(result::Heat3DCaseResult; time_s=nothing) -> (x -> T)

점 x (m)의 온도 (K). 비정상 해석은 남긴 두 시각 t₁ ≤ t ≤ t₂ 사이를 선형으로 잇는다: T(t) = T₁ + (T₂ − T₁) (t − t₁) / (t₂ − t₁).
점이 요소 밖으로 조금 벗어났으면 가까운 요소의 값을 늘여서 잰다. 부품에서 먼 점은 `ArgumentError`다.
"""
function NuriCore.temperature_field(result::Heat3DCaseResult; time_s::Union{Nothing, Real}=nothing)
    space, temperature_K = result.space, temperature_at_time(result, time_s)
    return function (x)
        value = surface_temperature(space, temperature_K, x)
        if value === nothing
            throw(ArgumentError("the heat case has no temperature at $(Tuple(x)) m; both cases must use the same shape and position"))
        end
        return value
    end
end

# 시각 `time_s`의 절점 온도.
function temperature_at_time(result::Heat3DCaseResult, time_s::Union{Nothing, Real})
    if time_s === nothing
        return result.temperature_K
    elseif result.transient === nothing
        throw(ArgumentError("a steady heat case has no time"))
    end
    times_s = result.transient.times_s
    if time_s < times_s[1] || time_s > times_s[end]
        throw(ArgumentError("time $(time_s) s is outside the heat case ($(times_s[1]) s to $(times_s[end]) s)"))
    end
    later = max(searchsortedfirst(times_s, time_s), 2)
    share = (time_s - times_s[later - 1]) / (times_s[later] - times_s[later - 1])
    before, after = result.transient.temperatures_K[later - 1], result.transient.temperatures_K[later]
    return before .+ share .* (after .- before)
end
