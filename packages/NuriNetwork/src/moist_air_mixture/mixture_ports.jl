# 혼합 습공기 부품의 공통 틀 (`MixtureComponent`)과 포트 대류, 절점 보존식, Newton 걸음 한도.

"""
    MixtureComponent{C}(base, air, settings)

미량 기체와 물방울이 있는 습공기 부품이다. `base`는 같은 이름의 습공기 부품 C (매개변수와 검사, 유량 식을 함께 쓴다),
`air`는 연결 묶음의 혼합 물성, `settings`는 혼합 습공기에만 있는 매개변수 묶음이다.
포트 하나는 절점 다섯 (`MIXTURE_PORT`)을 쓰고, 유량 묶음은 (ṁ, Φ, ṁ_w, ṁ_g, ṁ_d)다.
"""
struct MixtureComponent{C <: Component, S <: NamedTuple} <: Component
    base::C
    air::MoistAirMixtureProperties
    settings::S
end

# 부품마다 혼합 습공기에만 있는 매개변수의 기본값. 다른 키워드는 모두 `base`로 간다.
mixture_defaults(::Type{<:Component}) = (;)

# 혼합 매개변수의 검사. 부품마다 방법을 더한다.
checked_mixture_settings(::Type{<:Component}, settings) = settings

"""
    mixture_component(C; keywords...)

습공기 부품 C의 혼합 습공기 부품을 만든다. 키워드는 C의 키워드와 `mixture_defaults(C)`의 키워드다.
"""
function mixture_component(::Type{C}; keywords...) where {C <: Component}
    defaults = mixture_defaults(C)
    own = (; (key => value for (key, value) in pairs(keywords) if haskey(defaults, key))...)
    others = (; (key => value for (key, value) in pairs(keywords) if !haskey(defaults, key))...)
    settings = checked_mixture_settings(C, merge(defaults, own))
    return MixtureComponent(C(; others...), DEFAULT_MOIST_AIR_MIXTURE, settings)
end

function with_domain_parameters(component::MixtureComponent, port_parameters)
    air = port_parameters[1]
    base = with_domain_parameters(component.base, (air.moist_air,))
    return MixtureComponent(base, air, component.settings)
end

is_linear(::MixtureComponent) = false

function mixture_nonnegative(value, name)
    parameter = liquid_parameter(value, name)
    if parameter < 0
        throw(ArgumentError("$name must not be negative"))
    end
    return parameter
end

function mixture_share(value, name)
    parameter = mixture_nonnegative(value, name)
    if parameter > 1
        throw(ArgumentError("$name must not be greater than 1"))
    end
    return parameter
end

# 포트 k의 j번째 절점의 포트 번호 (j: 1 = p, 2 = T, 3 = x_w, 4 = x_g, 5 = r_d).
mixture_port(k, j) = 5 * (k - 1) + j

# 포트 k의 절점 조성 (x_w, x_g, r_d).
@inline node_fractions(point, view, k) = (across(point, view, mixture_port(k, 3)),
    across(point, view, mixture_port(k, 4)), across(point, view, mixture_port(k, 5)))

# 부품 안에서 포트로 나가는 조성: x̂_w, x̂_g = clamp(x, 0, 1), r̂_d = max(r_d, 0).
@inline outflow_fractions(x::MixtureFractions) =
    (moist_air_fraction(x[1]), moist_air_fraction(x[2]), x[3] < 0 ? zero(x[3]) : x[3])

"""
    mixture_port_convection(air, area_m2, p, T, x, flows, inner_total_enthalpy, inner_fractions;
        length_scale_m=√(4S/π)) -> (에너지, 수증기, 미량 기체, 물방울 식의 잔차)

포트 하나의 대류 식 넷이다. flows = (ṁ, Φ, ṁ_w, ṁ_g, ṁ_d)는 포트로 들어가는 유량이다. 확산 컨덕턴스
G = D ρ_a,atm S/L에서 M = √(ṁ² + 4G²)일 때 ṁ_i = (M + ṁ)/2 · x_i − (M − ṁ)/2 · x_i,I다.
수증기와 물방울은 D_w, 미량 기체는 D_g를 쓴다. 에너지 식은 `moist_air_port_convection`과 같다.
"""
@inline function mixture_port_convection(air, area_m2, p, T, x, flows, inner_total_enthalpy, inner_fractions;
        length_scale_m=sqrt(4 * area_m2 / π))
    mass_flow = flows[1]
    inflow_total_enthalpy = moist_air_inner_total_enthalpy(air, p, T, x, mass_flow, area_m2)
    thermal_conductance = air.atmospheric_air_conductivity_W_mK / air.atmospheric_air_specific_heat_J_kgK *
        area_m2 / length_scale_m
    diffusion_scale = air.atmospheric_air_density_kg_m3 * area_m2 / length_scale_m
    thermal_magnitude = sqrt(mass_flow^2 + 4 * thermal_conductance^2)
    vapor_magnitude = sqrt(mass_flow^2 + 4 * (air.vapor_diffusivity_m2_s * diffusion_scale)^2)
    trace_magnitude = sqrt(mass_flow^2 + 4 * (air.trace_gas_diffusivity_m2_s * diffusion_scale)^2)
    upwind(magnitude, outer, inner) = (magnitude + mass_flow) / 2 * outer - (magnitude - mass_flow) / 2 * inner
    return (flows[2] - upwind(thermal_magnitude, inflow_total_enthalpy, inner_total_enthalpy),
        flows[3] - upwind(vapor_magnitude, x[1], inner_fractions[1]),
        flows[4] - upwind(trace_magnitude, x[2], inner_fractions[2]),
        flows[5] - upwind(vapor_magnitude, x[3], inner_fractions[3]))
end

"""
    add_mixture_port_flows!(residual, jacobian, view, point, k, columns, sign)

포트 k의 절점 보존식 다섯에 내부 미지수 (열 `columns`)의 유량을 부호 `sign`으로 더한다.
"""
@inline function add_mixture_port_flows!(residual, jacobian, view, point, k, columns, sign)
    for j in 1:5
        port = mixture_port(k, j)
        add_flow!(residual, view, port, sign * point.z[columns[j]])
        add_jacobian!(jacobian, port_node(view, port), columns[j], sign)
    end
    return nothing
end

"""
    add_mixture_two_port_flows!(residual, jacobian, view, point)

두 포트 부품의 A에 내부 미지수 (1~5) = (ṁ, Φ, ṁ_w, ṁ_g, ṁ_d)를, B에 그 반대를 더한다.
"""
@inline function add_mixture_two_port_flows!(residual, jacobian, view, point)
    columns = ntuple(j -> view.internals[j], Val(5))
    add_mixture_port_flows!(residual, jacobian, view, point, 1, columns, 1.0)
    add_mixture_port_flows!(residual, jacobian, view, point, 2, columns, -1.0)
    return nothing
end

"""
    mixture_two_port_convection(air, area_m2, variables)

두 포트의 대류 식 여덟 (A 넷, B 넷)이다. variables는 (A 절점 5개, B 절점 5개, ṁ, Φ, ṁ_w, ṁ_g, ṁ_d, ht_I, x_w,I,
x_g,I, r_d,I, …) 순서다. 두 포트가 ht_I와 부품 안의 조성을 함께 쓴다.
"""
@inline function mixture_two_port_convection(air, area_m2, variables)
    flows = ntuple(j -> variables[10 + j], Val(5))
    inner_fractions = (variables[17], variables[18], variables[19])
    at_a = mixture_port_convection(air, area_m2, variables[1], variables[2],
        (variables[3], variables[4], variables[5]), flows, variables[16], inner_fractions)
    at_b = mixture_port_convection(air, area_m2, variables[6], variables[7],
        (variables[8], variables[9], variables[10]), map(-, flows), variables[16], inner_fractions)
    return (at_a..., at_b...)
end

# 두 포트 부품 내부 미지수의 시작값: 유량 0, ht_I = h(T_atm, x_w = 0.005), 조성 (0.005, 0, 0).
function mixture_two_port_start(air::MoistAirMixtureProperties)
    fractions = (nominal_across(MixtureAirWater), 0.0, 0.0)
    return [0.0, 0.0, 0.0, 0.0, 0.0, moist_air_enthalpy(air, air.atmospheric_temperature_K, fractions), fractions...]
end

# 조성 Newton 보정량 한도 [-]. 미량 기체는 거의 전부 (수소, 산소)일 수 있어서 비습도 하나만 있을 때보다 크다. 해는 바뀌지 않는다.
const MIXTURE_NEWTON_FRACTION_STEP = 0.1

# 포트 port_count개의 온도와 조성 절점 보정량을 자른다.
@inline function clip_mixture_port_steps!(step, view, port_count)
    for k in 1:port_count
        clip_newton_step!(step, port_node(view, mixture_port(k, 2)), TL_NEWTON_TEMPERATURE_STEP_K)
        for j in 3:5
            clip_newton_step!(step, port_node(view, mixture_port(k, j)), MIXTURE_NEWTON_FRACTION_STEP)
        end
    end
    return nothing
end

# 부품 안의 전엔탈피 (내부 미지수 first)와 조성 (first + 1 ~ first + 3)의 보정량 한도.
@inline function clip_mixture_inner_steps!(step, air, view, first)
    clip_newton_step!(step, view.internals[first], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(air))
    for j in 1:3
        clip_newton_step!(step, view.internals[first + j], MIXTURE_NEWTON_FRACTION_STEP)
    end
    return nothing
end
