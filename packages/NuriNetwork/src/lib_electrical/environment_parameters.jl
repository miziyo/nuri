# 작업 313e: Environment Parameters (SPICE 회로의 온도와 GMIN). PC 측정 docs/problems/313c-pc-probe.md 7절.
#
# 공통 영역 매개변수 틀 (domain_parameters.jl의 resolve_domain_parameters)을 전기 분야에 쓴다. 공통 파일은 바꾸지 않고
# 여기서 전기 분야의 메서드만 더한다. 같은 전기 연결 묶음 (부품의 모든 전기 포트와 ground를 잇는 묶음)에 이 블록이
# 하나 있으면 그 묶음의 SPICE 부품을 블록의 온도·GMIN으로 다시 만든다. 블록이 없으면 부품을 그대로 쓴다.

"""
    EnvironmentParameters(; temperature_K=300.15, minimum_conductance_S=1e-12)

Simscape Environment Parameters다. 포트 하나 (전기), 전류는 0이다. 같은 전기 연결 묶음의 SPICE 부품에 회로 온도
T [K]와 GMIN [S]을 준다 (`NetworkBlock`을 만들 때). 받는 부품과 바뀌는 값:

- `SpiceDiode`, `SpiceNMOS`, `SpicePMOS`: `circuit_temperature_K = T`, `GMIN`. 소자 온도는 T + TOFFSET이고
  `temperature = :fixed`면 TFIXED라서 GMIN만 바뀐다.
- `SpiceResistor`: `temperature_K = T`.
- `SpiceDCCurrentSource(; minimum_conductance=true)`: 병렬 GMIN.

블록이 없는 묶음은 부품의 키워드를 그대로 쓴다 (기본값 300.15 K, 1e-12 S는 블록 기본값과 같다). 한 묶음에 블록이
둘이면 오류다. 블록이 있는 묶음에서는 SPICE Diode·MOS·Resistor의 같은 값 키워드 (`circuit_temperature_K`, `GMIN`,
`temperature_K`)를 블록 값이 대신한다 (케이스 파일이 기본값을 적어 두어도 같은 블록이 되게). SPICE DC Current Source의
`GMIN`을 직접 주면 어느 쪽을 쓸지 모르므로 오류다. 묶음은 공통 영역 매개변수 규칙을 따른다: ground는 한 절점이고
한 부품의 전기 포트는 모두 한 묶음이다.
"""
struct EnvironmentParameters <: Component
    temperature_K::Float64
    minimum_conductance_S::Float64
end

function EnvironmentParameters(; temperature_K=300.15, minimum_conductance_S=1e-12)
    return EnvironmentParameters(positive_electrical_parameter(temperature_K, :temperature_K),
        ee_nonnegative_parameter(minimum_conductance_S, :minimum_conductance_S))
end

port_domains(::EnvironmentParameters) = (Electrical,)
evaluate!(residual, jacobian, ::EnvironmentParameters, view, point, mode) = nothing

function domain_parameter_source(component::EnvironmentParameters)
    return (temperature_K=component.temperature_K, minimum_conductance_S=component.minimum_conductance_S)
end

# 전기 분야는 연결 묶음마다 환경을 공유한다. 블록이 없는 묶음은 nothing (부품 키워드를 그대로 쓴다).
has_domain_parameters(::Type{Electrical}) = true
default_domain_parameters(::Type{Electrical}) = nothing

"""
    ee_environment_keywords(given, environment, temperature_keyword, conductance_keyword)

사용자 키워드 `given`에 환경 (T, GMIN)을 덧붙인 키워드 모음을 돌려준다. 키워드 이름이 `nothing`이면 그 값은
넘기지 않는다. 같은 이름을 사용자가 이미 주었으면 ArgumentError다.
"""
function ee_environment_keywords(given::NamedTuple, environment, temperature_keyword, conductance_keyword)
    added = Pair{Symbol, Float64}[]
    if temperature_keyword !== nothing
        push!(added, temperature_keyword => environment.temperature_K)
    end
    if conductance_keyword !== nothing
        push!(added, conductance_keyword => environment.minimum_conductance_S)
    end
    for (name, _) in added
        if haskey(given, name)
            throw(ArgumentError("$name is set by EnvironmentParameters in the same circuit; remove the keyword"))
        end
    end
    return merge(given, NamedTuple(added))
end

"""
    ee_environment_keywords(resolved::AbstractDict, environment, temperature_keyword, conductance_keyword)

부품이 기본값까지 모두 담은 키워드 `resolved` (`ee_resolved_keywords`)에서 환경 값 (T, GMIN)을 블록 값으로 바꾼 사본을
돌려준다. 같은 묶음에 환경 블록이 있으면 부품의 그 키워드 값은 쓰이지 않는다.
"""
function ee_environment_keywords(resolved::AbstractDict, environment, temperature_keyword, conductance_keyword)
    keywords = copy(resolved)
    if temperature_keyword !== nothing
        keywords[temperature_keyword] = environment.temperature_K
    end
    if conductance_keyword !== nothing
        keywords[conductance_keyword] = environment.minimum_conductance_S
    end
    return keywords
end

# 부품의 전기 포트는 모두 한 묶음이라 첫 포트의 환경을 쓴다.
ee_port_environment(port_parameters) = first(port_parameters)

function with_domain_parameters(component::SpiceDiode, port_parameters)
    environment = ee_port_environment(port_parameters)
    if environment === nothing
        return component
    end
    return SpiceDiode(; ee_environment_keywords(component.keywords, environment, :circuit_temperature_K, :GMIN)...)
end

function with_domain_parameters(component::SpiceMOSCore, port_parameters)
    environment = ee_port_environment(port_parameters)
    if environment === nothing
        return component
    end
    return SpiceNMOS(; ee_environment_keywords(component.keywords, environment, :circuit_temperature_K, :GMIN)...).core
end

function with_domain_parameters(component::SpiceResistor, port_parameters)
    environment = ee_port_environment(port_parameters)
    if environment === nothing
        return component
    end
    return SpiceResistor(; ee_environment_keywords(component.keywords, environment, :temperature_K, nothing)...)
end

function with_domain_parameters(component::SpiceDCCurrentSourceGMIN, port_parameters)
    environment = ee_port_environment(port_parameters)
    if environment === nothing
        return component
    end
    return SpiceDCCurrentSource(; ee_environment_keywords(component.keywords, environment, nothing, :GMIN)...)
end
