# 열전도 케이스의 온도를 구조 해석에 넣는다 (열응력, 한 방향 연결).

const HEAT_CASE_SOLVERS = ("heat3d_steady", "heat3d_transient")

"""
    HeatCaseRise(field, reference_K, shape)

열전도 해석이 준 온도 (`field`)에서 응력이 없던 온도를 뺀 변화: ΔT(x) = T(x) − T_ref.
구조의 요소는 물체 밖으로 나가므로, `shape` 밖의 점에서는 가장 가까운 표면의 온도를 쓴다.
"""
struct HeatCaseRise{F, S <: Shape}
    field::F
    reference_K::Float64
    shape::S
end

(rise::HeatCaseRise)(x) = rise.field(nearest_inside_point(rise.shape, point3(x))) - rise.reference_K

# 점 x가 형상 밖이면 가장 가까운 표면의 점: x − φ ∇φ. 기본 도형을 뺀 모서리에서는 φ가 거리와 조금 다르므로 되풀이한다.
function nearest_inside_point(shape::Shape, x::Point3)
    for _ in 1:4
        distance = signed_distance(shape, x)
        if distance <= 0
            return x
        end
        step = max(1e-3 * distance, 1e-9)
        slope = ntuple(3) do axis
            shift = ntuple(other -> other == axis ? step : 0.0, 3)
            (signed_distance(shape, add3(x, shift)) - signed_distance(shape, sub3(x, shift))) / (2 * step)
        end
        size = max(norm3(slope), 1e-6)
        x = sub3(x, scale3(slope, distance / size))
    end
    return x
end

"""
    with_heat_case(params, log) -> params

`[temperature] heat_case`가 있으면 그 케이스를 한 번 풀고, 표를 푼 온도 (`"solved"` => x -> T(x))와 `reference`로 바꾼 케이스를 준다. 없으면 그대로 준다.
부품과 격자를 여러 번 바꿔 풀어도 열전도는 한 번만 푼다.
"""
function with_heat_case(params::AbstractDict, log::NuriCore.DecisionLog)
    table = get(params, "temperature", Dict{String, Any}())
    if !haskey(table, "heat_case")
        return params
    end
    others = setdiff(keys(table), ("heat_case", "reference", "time"))
    if !isempty(others)
        throw(ArgumentError("[temperature] heat_case cannot be mixed with $(join(sort!(collect(others)), ", "))"))
    elseif !haskey(table, "reference")
        throw(ArgumentError("[temperature] heat_case needs reference, the stress-free temperature in K"))
    end
    case = NuriCore.load_case(table["heat_case"])
    if case.solver ∉ HEAT_CASE_SOLVERS
        throw(ArgumentError("heat_case must use $(join(HEAT_CASE_SOLVERS, " or ")), not $(case.solver)"))
    end
    result = NuriCore.run_case(case)
    solved = NuriCore.temperature_field(result; time_s=get(table, "time", nothing))
    push!(log, NuriCore.SettingDecision("temperature.heat_case", table["heat_case"], :user, "케이스 '$(case.name)'의 온도를 한 번 풀어 열 변형에 씀"))
    return merge(params, Dict{String, Any}("temperature" => Dict{String, Any}("solved" => solved, "reference" => Float64(table["reference"]))))
end
