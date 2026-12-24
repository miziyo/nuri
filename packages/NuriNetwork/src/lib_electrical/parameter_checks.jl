# 작업 폴더 lib_electrical의 매개변수 검사 도우미다.

# 유한한 음이 아닌 값을 Float64로 돌려준다.
function ee_nonnegative_parameter(value, name)
    parameter = finite_electrical_parameter(value, name)
    if parameter < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return parameter
end

# 포트 a에서 b로 흐르는 q = G (e_a − e_b) + q₀의 잔차와 ∂q/∂e를 더한다.
@inline function ee_stamp_branch!(residual, jacobian, view, point, port_a, port_b, conductance_S, offset_A=0.0)
    current_A = offset_A + conductance_S * (across(point, view, port_a) - across(point, view, port_b))
    add_flow!(residual, view, port_a, current_A)
    add_flow!(residual, view, port_b, -current_A)
    stamp_conductance!(jacobian, view, port_a, port_b, conductance_S)
    return nothing
end

"""
    ee_resolved_keywords(values)

생성 함수가 받은 키워드 전부 (기본값 포함)를 `Dict{Symbol, Any}`로 돌려준다. 회로 환경 (`EnvironmentParameters`)을
받을 때 부품을 다시 만드는 데 쓴다. Dict로 두면 값을 기본값 그대로 적은 경우와 적지 않은 경우가 같은 값이 된다
(`isequal(1, 1.0)`).
"""
ee_resolved_keywords(values::NamedTuple) = Dict{Symbol, Any}(pairs(values))
