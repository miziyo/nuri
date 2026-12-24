# 3D 열전도 문제의 정의: 형상, 물성, 열원, 경계 조건.
#
#   ρc ∂T/∂t − ∇·(k ∇T) = f        (Ω 안)
#   T = T_D                          (온도 경계)
#   k ∂T/∂n = q_in                   (열유속 경계, q_in은 물체로 들어가는 열유속 W/m²)
#   k ∂T/∂n = −h_c (T − T_∞)         (대류 경계)
#   k ∂T/∂n = −εσ (T⁴ − T_∞⁴) − h_c (T − T_∞)   (복사 경계, `radiation.jl`)
#   k ∂T/∂n = 0                      (나머지 경계: 단열)

"""
    BoundarySelector

경계 조건을 적용할 경계 부분을 고른다. `selects(selector, x, h)`가 참인 경계 점에 적용한다.
"""
abstract type BoundarySelector end

"""
    AllBoundary()

경계 전체.
"""
struct AllBoundary <: BoundarySelector end

selects(::AllBoundary, x, h) = true

"""
    RegionSelector(region; tolerance_cells=1e-6)

경계 점 x가 영역 도형 `region` 안이면 (φ_region(x) ≤ tolerance_cells · h) 고른다.
h는 그 점이 있는 요소의 크기다. 여유를 크게 주면 이웃 면의 모서리 근처 점까지 골라 오차가 O(h)가 된다.

- 평평한 면: 그 면을 담는 얇은 상자 (예: 두께 1e-9 m).
- 곡면: 적분점은 1차 보간 경계 위에 있어 참 경계에서 O(h²)만큼 떨어진다. 곡면을 여유 있게 담는 영역을 쓴다.
"""
struct RegionSelector{S <: Shape} <: BoundarySelector
    region::S
    tolerance_cells::Float64
end

RegionSelector(region::Shape; tolerance_cells::Real=1e-6) = RegionSelector(region, Float64(tolerance_cells))

selects(selector::RegionSelector, x, h) = signed_distance(selector.region, x) <= selector.tolerance_cells * h

"""
    PredicateSelector(predicate)

`predicate(x)`가 참인 경계 점을 고른다 (영향 추정의 국부 문제 등 내부용).
"""
struct PredicateSelector{F} <: BoundarySelector
    predicate::F
end

selects(selector::PredicateSelector, x, h) = selector.predicate(x)

"""
    ThermalBoundaryCondition

경계 조건의 상위 타입. 값은 수 또는 함수 `(x, t) -> 값`이다.
"""
abstract type ThermalBoundaryCondition end

"""
    TemperatureBC(selector, temperature_K)

온도 경계 T = T_D. 잘린 칸에서는 니체 (Nitsche) 방법으로 약하게 준다 (`assemble_system`).
"""
struct TemperatureBC{S <: BoundarySelector, V} <: ThermalBoundaryCondition
    selector::S
    temperature_K::V
end

"""
    HeatFluxBC(selector, flux_in_W_m2)

열유속 경계 k ∂T/∂n = q_in. q_in > 0이면 열이 물체로 들어간다.
"""
struct HeatFluxBC{S <: BoundarySelector, V} <: ThermalBoundaryCondition
    selector::S
    flux_in_W_m2::V
end

"""
    ConvectionBC(selector, coefficient_W_m2K, ambient_K)

대류 경계 k ∂T/∂n = −h_c (T − T_∞).
"""
struct ConvectionBC{S <: BoundarySelector, V, W} <: ThermalBoundaryCondition
    selector::S
    coefficient_W_m2K::V
    ambient_K::W
end

"""
    RadiationBC(selector, emissivity, ambient_K; coefficient_W_m2K=0)

주위로 복사하는 경계 k ∂T/∂n = −εσ (T⁴ − T_∞⁴) − h_c (T − T_∞). 온도는 절대 온도 (K)다.
주위는 표면보다 훨씬 크고 온도가 고르다고 본다. 면끼리 주고받는 복사는 `CavityRadiationBC`다. `coefficient_W_m2K`를 주면 같은 주위 온도의 대류도 함께 준다.
"""
struct RadiationBC{S <: BoundarySelector, W} <: ThermalBoundaryCondition
    selector::S
    emissivity::Float64
    ambient_K::W
    coefficient_W_m2K::Float64
end

function RadiationBC(selector::BoundarySelector, emissivity::Real, ambient_K; coefficient_W_m2K::Real=0.0)
    if emissivity <= 0 || emissivity > 1
        throw(ArgumentError("emissivity must be between 0 and 1, got $(emissivity)"))
    end
    if ambient_K isa Real && ambient_K < 0
        throw(ArgumentError("radiation needs absolute temperatures in kelvin, got an ambient of $(ambient_K)"))
    end
    if coefficient_W_m2K < 0
        throw(ArgumentError("the convection coefficient must be nonnegative, got $(coefficient_W_m2K)"))
    end
    return RadiationBC(selector, Float64(emissivity), ambient_K, Float64(coefficient_W_m2K))
end

"""
    CavityRadiationBC(selector, emissivity, cavity; ambient_K=nothing)

`cavity`의 이름이 같은 면끼리 주고받는 복사열. 다른 부품의 면도 함께 넣을 수 있다. 부품이 사이를 막으면 서로 보지 못한다.

- `ambient_K`를 주면 열린 공동이다. 다른 면이 보이지 않는 방향으로는 온도가 `ambient_K`인 주위와 주고받는다. 면마다 다른 값을 줄 수 있다.
- 주지 않으면 닫힌 공동이다. 조각마다 보는 비율의 합을 1로 맞춘다.
"""
struct CavityRadiationBC{S <: BoundarySelector, W} <: ThermalBoundaryCondition
    selector::S
    emissivity::Float64
    cavity::String
    ambient_K::W
end

function CavityRadiationBC(selector::BoundarySelector, emissivity::Real, cavity::AbstractString="cavity"; ambient_K=nothing)
    if emissivity <= 0 || emissivity > 1
        throw(ArgumentError("emissivity must be between 0 and 1, got $(emissivity)"))
    elseif ambient_K isa Real && ambient_K < 0
        throw(ArgumentError("radiation needs absolute temperatures in kelvin, got an ambient of $(ambient_K)"))
    end
    return CavityRadiationBC(selector, Float64(emissivity), String(cavity), ambient_K)
end

"""
    HeatProblem3D(shape; conductivity_W_mK, source_W_m3=0, boundary_conditions=[],
                  density_heat_capacity_J_m3K=0, initial_temperature_K=0)

열전도 문제. 경계 점마다 `boundary_conditions`를 앞에서부터 보고 처음 고른 조건을 쓴다.
어느 조건도 고르지 않은 경계는 단열이다. `source_W_m3`는 수 또는 함수 `(x, t) -> f`다.
"""
struct HeatProblem3D{S <: Shape, F, I}
    shape::S
    conductivity_W_mK::Float64
    source_W_m3::F
    boundary_conditions::Vector{ThermalBoundaryCondition}
    density_heat_capacity_J_m3K::Float64
    initial_temperature_K::I
end

function HeatProblem3D(shape::Shape; conductivity_W_mK::Real, source_W_m3=0.0,
                       boundary_conditions=ThermalBoundaryCondition[],
                       density_heat_capacity_J_m3K::Real=0.0, initial_temperature_K=0.0)
    if conductivity_W_mK <= 0
        throw(ArgumentError("conductivity must be positive, got $(conductivity_W_mK)"))
    end
    if density_heat_capacity_J_m3K < 0
        throw(ArgumentError("density * heat capacity must be nonnegative, got $(density_heat_capacity_J_m3K)"))
    end
    conditions = ThermalBoundaryCondition[condition for condition in boundary_conditions]
    return HeatProblem3D(shape, Float64(conductivity_W_mK), source_W_m3, conditions,
                         Float64(density_heat_capacity_J_m3K), initial_temperature_K)
end

"""
    with_shape(problem, shape) -> HeatProblem3D

같은 물성과 경계 조건으로 형상만 바꾼 문제 (defeaturing 비교용).
"""
function with_shape(problem::HeatProblem3D, shape::Shape)
    return HeatProblem3D(shape, problem.conductivity_W_mK, problem.source_W_m3, problem.boundary_conditions,
                         problem.density_heat_capacity_J_m3K, problem.initial_temperature_K)
end

"""
    evaluate_data(value, x, t) -> Float64

자료 값: 수이면 그대로, 함수이면 `value(x, t)`.
"""
evaluate_data(value::Real, x, t) = Float64(value)
evaluate_data(value, x, t) = Float64(value(x, t))

"""
    boundary_condition_at(problem, x, h) -> Union{ThermalBoundaryCondition, Nothing}

경계 점 x에 적용할 조건. 없으면 `nothing` (단열).
"""
function boundary_condition_at(problem::HeatProblem3D, x, h)
    for condition in problem.boundary_conditions
        if selects(condition.selector, x, h)
            return condition
        end
    end
    return nothing
end

"""
    reference_temperature(problem) -> Float64

목표값의 기준 온도 T_ref: 상수인 온도 경계 값과 대류, 복사의 주위 온도 가운데 가장 작은 값.
없으면 0 K. 온도의 상대 변화는 절대 온도가 아니라 T − T_ref로 재야 의미가 있다.
"""
function reference_temperature(problem::HeatProblem3D)
    candidates = Float64[]
    for condition in problem.boundary_conditions
        if condition isa TemperatureBC && condition.temperature_K isa Real
            push!(candidates, condition.temperature_K)
        elseif condition isa Union{ConvectionBC, RadiationBC, CavityRadiationBC} && condition.ambient_K isa Real
            push!(candidates, condition.ambient_K)
        end
    end
    return isempty(candidates) ? 0.0 : minimum(candidates)
end

"""
    boundary_partitions(problem) -> Vector{Shape}

경계 조건이 `RegionSelector`로 고른 영역 도형 목록 (경계 적분점을 영역별로 나누는 데 쓴다).
"""
function boundary_partitions(problem::HeatProblem3D)
    regions = Shape[]
    for condition in problem.boundary_conditions
        if condition.selector isa RegionSelector
            push!(regions, condition.selector.region)
        end
    end
    return regions
end

"""
    Q1Space(problem, tree; subdivisions=1, aggregation_threshold=0.25)

문제의 형상과 경계 조건 영역으로 Q1 공간을 만든다 (`surface_partitions = boundary_partitions(problem)`).
"""
function Q1Space(problem::HeatProblem3D, tree::Octree; subdivisions::Integer=1, aggregation_threshold::Real=0.25)
    return Q1Space(problem.shape, tree; subdivisions=subdivisions, aggregation_threshold=aggregation_threshold,
                   surface_partitions=boundary_partitions(problem))
end
