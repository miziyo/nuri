# 밸브 부품의 유체 물성 필드를 연결 묶음의 물성으로 바꾸는 공통 도우미다.

"""
    replace_valve_fluid(component, fluid)

필드 `fluid`만 바꾼 같은 타입의 부품을 새로 만든다. 다른 필드는 그대로 둔다.
부품 타입은 필드 순서대로 값을 받는 기본 생성자를 가져야 한다.
"""
function replace_valve_fluid(component::T, fluid) where {T}
    values = Any[]
    for name in fieldnames(T)
        if name === :fluid
            push!(values, fluid)
        else
            push!(values, getfield(component, name))
        end
    end
    return T(values...)
end
