# 시간에 따라 변하는 온도, 열, 주위 온도 (케이스의 `time_profile`).

"""
    TimedValue(scale, signal)

`scale` × g(t)인 조건의 값. g는 `NuriCore.SineSignal`이나 `NuriCore.TableSignal`이다.
g가 갑자기 바뀌는 시각에는 바뀌기 바로 앞의 값이다. 후방 오일러와 BDF2는 단계 끝 시각의 값을 그 단계 전체에 쓰기 때문이다.
"""
struct TimedValue{S}
    scale::Float64
    signal::S
end

(value::TimedValue)(x, t) = value.scale * value.signal(t - 1e-9 * NuriCore.shortest_change(value.signal))

# 값이 닿는 범위 (작은 값, 큰 값). 함수이면 범위를 모르므로 `nothing`이다.
value_range(value) = nothing
value_range(value::Real) = (Float64(value), Float64(value))
value_range(value::TimedValue) = minmax((value.scale .* NuriCore.factor_range(value.signal))...)

# 조건에서 시간에 따라 바뀔 수 있는 값과, 그 값을 바꾼 조건.
timed_part(condition::TemperatureBC) = condition.temperature_K
timed_part(condition::HeatFluxBC) = condition.flux_in_W_m2
timed_part(condition::Union{ConvectionBC, RadiationBC}) = condition.ambient_K
timed_part(condition::CavityRadiationBC) = condition.ambient_K === nothing ? 0.0 : condition.ambient_K
with_timed_part(condition::TemperatureBC, value) = TemperatureBC(condition.selector, value)
with_timed_part(condition::HeatFluxBC, value) = HeatFluxBC(condition.selector, value)
with_timed_part(condition::ConvectionBC, value) = ConvectionBC(condition.selector, condition.coefficient_W_m2K, value)
with_timed_part(condition::RadiationBC, value) = RadiationBC(condition.selector, condition.emissivity, value, condition.coefficient_W_m2K)
with_timed_part(condition::CavityRadiationBC, value) =
    condition.ambient_K === nothing ? condition : CavityRadiationBC(condition.selector, condition.emissivity, condition.cavity, value)

# 열원과 조건의 값 (열원이 첫째)과, 그 값을 바꾼 문제.
problem_values(problem::HeatProblem3D) = Any[problem.source_W_m3; Any[timed_part(condition) for condition in problem.boundary_conditions]]

function with_values(problem::HeatProblem3D, values)
    conditions = ThermalBoundaryCondition[with_timed_part(condition, value) for (condition, value) in zip(problem.boundary_conditions, values[2:end])]
    return HeatProblem3D(problem.shape, problem.conductivity_W_mK, values[1], conditions, problem.density_heat_capacity_J_m3K, problem.initial_temperature_K)
end

"""
    shortest_change(problem) -> Float64

시간에 따라 변하는 값을 놓치지 않으려면 시간 간격이 이 길이 (s)보다 짧아야 한다. `TimedValue`가 없으면 `Inf`다.
"""
shortest_change(problem) = minimum((NuriCore.shortest_change(value.signal) for value in problem_values(problem) if value isa TimedValue); init=Inf)

"""
    load_in_time(operator) -> (t -> 하중 벡터)

시각 t의 하중 벡터를 주는 함수. 값이 모두 수나 `TimedValue`이면 하중은 F₀ + Σ gᵢ(t) Fᵢ다. 그러면 Fᵢ를 한 번씩만 조립한다.
다른 함수가 있으면 시각마다 조립한다.
"""
function load_in_time(operator::HeatOperator)
    values = problem_values(operator.problem)
    if !all(value -> value isa Union{Real, TimedValue}, values)
        return t -> assemble_load(operator, t)
    end
    load_of(values) = assemble_load(HeatOperator(with_values(operator.problem, values), operator.space, operator.stiffness, operator.mass,
                                                 operator.nitsche_penalty, operator.surface_conditions), 0.0)
    constant = load_of([value isa Real ? value : 0.0 for value in values])
    timed = findall(value -> value isa TimedValue, values)
    parts = [load_of([other == number ? 1.0 : 0.0 for other in eachindex(values)]) for number in timed]
    return function (t)
        load = copy(constant)
        for (number, part) in zip(timed, parts)
            load .+= values[number]((0.0, 0.0, 0.0), t) .* part
        end
        return load
    end
end

"""
    with_farthest_values(problem) -> HeatProblem3D

`TimedValue`를 처음 온도 (열이면 0)에서 가장 먼 값으로 바꾼 문제. 특징의 영향은 정상 상태로 어림하므로, 시각 0의 값이 0이어도 영향을 놓치지 않는다.
"""
function with_farthest_values(problem::HeatProblem3D)
    first_K = problem.initial_temperature_K
    function farthest(value, start)
        if value isa TimedValue
            lowest, highest = value_range(value)
            return abs(lowest - start) > abs(highest - start) ? lowest : highest
        end
        return value
    end
    starts = [0.0; [condition isa HeatFluxBC || !(first_K isa Real) ? 0.0 : Float64(first_K) for condition in problem.boundary_conditions]]
    return with_values(problem, map(farthest, problem_values(problem), starts))
end
