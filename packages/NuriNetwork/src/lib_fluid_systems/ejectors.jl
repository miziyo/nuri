# 506d 기체·습공기 이젝터. 노즐, 흡입 목, 정압 혼합과 충격파 뒤의 압력 회복을 계산한다.
struct FluidEjector{F} <: Component
    throat_m2::Float64
    nozzle_ratio::Float64
    chamber_ratio::Float64
    secondary_min::Float64
    primary_efficiency::Float64
    secondary_efficiency::Float64
    expansion_efficiency::Float64
    mixing_efficiency::Float64
    areas_m2::NTuple{3,Float64}
    fluid::F
end

"""
    EjectorG(; throat_area_m2=1e-4, nozzle_ratio=3, chamber_ratio=8, ...)

기체 이젝터. A는 주유동 입구, B는 디퓨저 출구, S는 흡입구다.
등엔트로피 팽창과 정압 혼합으로 두 입구 질량 유량 [kg/s]을 결정한다.
A의 압력이 S보다 높고 두 입구에 유입이 있는 운전 영역만 다룬다.
"""
const EjectorG = FluidEjector{GasProperties}

"""
    EjectorMA(; throat_area_m2=1e-4, nozzle_ratio=3, chamber_ratio=8, ...)

습공기 이젝터. A와 S에서 유입되는 습공기의 비습도는 달라도 된다.
두 유입의 질량 유량으로 비열과 기체 상수를 평균하고 B에서 혼합 유체를 배출한다.
"""
const EjectorMA = FluidEjector{MoistAirProperties}

function FluidEjector{F}(; throat_area_m2=1e-4, nozzle_ratio=3, chamber_ratio=8, minimum_secondary_ratio=0.1,
        primary_efficiency=0.95, secondary_efficiency=0.85, expansion_efficiency=0.88, mixing_efficiency=0.84,
        area_A_m2=0.01, area_B_m2=0.01, area_S_m2=0.01) where {F}
    throat = positive_area_parameter(throat_area_m2, :throat_area_m2)
    nozzle = positive_liquid_parameter(nozzle_ratio, :nozzle_ratio)
    chamber = positive_liquid_parameter(chamber_ratio, :chamber_ratio)
    lower = positive_liquid_parameter(minimum_secondary_ratio, :minimum_secondary_ratio)
    if nozzle < 1 || chamber < nozzle + lower
        throw(ArgumentError("the mixing chamber must accommodate the nozzle and the minimum secondary throat"))
    end
    primary = turbine_efficiency(primary_efficiency, :primary_efficiency)
    secondary = turbine_efficiency(secondary_efficiency, :secondary_efficiency)
    expansion = turbine_efficiency(expansion_efficiency, :expansion_efficiency)
    mixing = turbine_efficiency(mixing_efficiency, :mixing_efficiency)
    areas = (positive_area_parameter(area_A_m2, :area_A_m2), positive_area_parameter(area_B_m2, :area_B_m2),
        positive_area_parameter(area_S_m2, :area_S_m2))
    fluid = F === GasProperties ? DEFAULT_GAS : DEFAULT_MOIST_AIR
    return FluidEjector{F}(throat, nozzle, chamber, lower, primary, secondary, expansion, mixing, areas, fluid)
end

function with_domain_parameters(c::FluidEjector, ports)
    return typeof(c)(c.throat_m2, c.nozzle_ratio, c.chamber_ratio, c.secondary_min, c.primary_efficiency,
        c.secondary_efficiency, c.expansion_efficiency, c.mixing_efficiency, c.areas_m2, ports[1])
end

port_domains(c::EjectorG) = junction_ports(c, GAS_PORT)
port_domains(c::EjectorMA) = junction_ports(c, MOIST_AIR_PORT)
port_node_suffixes(c::EjectorG) = junction_ports(c, GAS_PORT_SUFFIXES)
port_node_suffixes(c::EjectorMA) = junction_ports(c, MOIST_AIR_PORT_SUFFIXES)
is_linear(::FluidEjector) = false

# 질량 유량 3개, 에너지 유량 3개, 전엔탈피, 유출 온도 3개, 혼합 압력비, 비열비.
# 습공기는 에너지 유량 다음에 수증기 유량 3개, 전엔탈피 다음에 비습도를 둔다.
component_internals(::EjectorG) = 12
component_internals(::EjectorMA) = 16

function initial_internals(c::EjectorG)
    t = c.fluid.atmospheric_temperature_K
    return [zeros(6); gas_enthalpy(c.fluid, t); fill(t, 3); 0.53; 1.4]
end

function initial_internals(c::EjectorMA)
    return [zeros(9); moist_air_two_port_start(c.fluid)[4:5]; fill(c.fluid.atmospheric_temperature_K, 3); 0.53; 1.4]
end

function limit_newton_step!(c::FluidEjector, view, point, step)
    rows = view.internals
    if c isa EjectorMA
        clip_moist_air_port_steps!(step, view, 3)
        clip_newton_step!(step, rows[10], TL_NEWTON_TEMPERATURE_STEP_K * moist_air_enthalpy_scale(c.fluid))
        clip_newton_step!(step, rows[11], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    else
        clip_port_temperature_steps!(step, view, 3)
        clip_newton_step!(step, rows[7], gas_enthalpy_step_limit(c.fluid))
    end
    for i in 2:4
        clip_newton_step!(step, rows[end-i], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    clip_newton_step!(step, rows[end-1], 0.1)
    clip_newton_step!(step, rows[end], 0.05)
    return nothing
end

# 무차원 유량 계수. 비열비도 미지수여서 지수와 밑을 모두 미분한다.
@inline function ejector_flux(ratio, exponent)
    velocity = sqrt(2 * (1 - exp(exponent * log(ratio))) / exponent)
    return exp((1 - exponent) * log(ratio)) * velocity
end

@inline function diffuser_recovery(mach_squared, gamma)
    if mach_squared <= 1
        return exp(gamma / (gamma - 1) * log(1 + (gamma - 1) * mach_squared / 2))
    end
    shock = 1 + 2 * gamma / (gamma + 1) * (mach_squared - 1)
    return exp((gamma * log((gamma + 1) * mach_squared / 2) - log(shock)) / (gamma - 1))
end

@inline ejector_properties(f::GasProperties, t, x) = (specific_gas_constant(f.model), gas_specific_heat(f))
@inline ejector_properties(f::MoistAirProperties, t, x) = (moist_air_gas_constant(f, x), moist_air_specific_heat(f, t, x))

function ejector_state(c, pa, ta, xa, pb, ps, ts, xs, pressure, gamma)
    a = max(pa, 1.0)
    s = max(ps, 1.0)
    t_a = max(ta, 1.0)
    t_s = max(ts, 1.0)
    g = max(gamma, 1.001)
    exponent = (g - 1) / g
    critical = exp(log(2 / (g + 1)) / exponent)
    r_s = two_phase_clamp(pressure, 1e-6, 1 - 1e-8)
    r_a = two_phase_clamp(r_s * s / a, 1e-6, 1 - 1e-8)
    gas_a, cp_a = ejector_properties(c.fluid, t_a, xa)
    gas_s, cp_s = ejector_properties(c.fluid, t_s, xs)
    # 주유동은 목에서 질식한 뒤에도 팽창하고, 흡입구 속도는 음속에서 제한된다.
    choke = ejector_flux(critical, exponent)
    expanded = c.expansion_efficiency * choke / ejector_flux(min(r_a, critical), exponent)
    opening = c.chamber_ratio - max(expanded, c.nozzle_ratio)
    area_s = c.throat_m2 * max(opening, c.secondary_min)
    primary = c.throat_m2 * a * sqrt(c.primary_efficiency / (gas_a * t_a)) * ejector_flux(max(r_a, critical), exponent)
    secondary = area_s * s * sqrt(c.secondary_efficiency / (gas_s * t_s)) * ejector_flux(max(r_s, critical), exponent)
    w = primary / (primary + secondary)
    cp = w * cp_a + (1 - w) * cp_s
    gas = w * gas_a + (1 - w) * gas_s
    velocity_a = sqrt(2 * gas_a * t_a * (1 - exp(exponent * log(r_a))) / exponent)
    velocity_s = sqrt(2 * gas_s * t_s * (1 - exp(exponent * log(max(r_s, critical)))) / exponent)
    mixed = c.mixing_efficiency * (w * velocity_a + (1 - w) * velocity_s)
    temperature = w * t_a + (1 - w) * t_s - exponent * mixed^2 / (2 * gas)
    mach_squared = mixed^2 / (g * gas * max(temperature, 1.0))
    recovery = diffuser_recovery(mach_squared, g)
    required = max(critical * min(1.0, a / s), pb / (s * recovery))
    return (; primary, secondary, required, gamma=cp / (cp - gas), opening, mach_squared, recovery, temperature)
end

function ejector_inputs(c, view, point)
    n = component_internals(c)
    stride = c isa EjectorMA ? 3 : 2
    xa = stride == 3 ? across(point, view, 3) : 0.0
    xs = stride == 3 ? across(point, view, 9) : 0.0
    return (across(point, view, 1), across(point, view, 2), xa, across(point, view, 1+stride),
        across(point, view, 1+2stride), across(point, view, 2+2stride), xs,
        internal(point, view, n-1), internal(point, view, n))
end

function component_outputs!(outputs, c::FluidEjector, view, point, mode)
    inputs = ejector_inputs(c, view, point)
    pa, _, _, pb, ps, _, _, ratio, _ = inputs
    if pa <= ps || ps <= 0 || pb <= 0 || ratio >= 1 - 1e-8 || ratio <= 1e-6
        throw(DomainError((pa, pb, ps, ratio), "ejector requires forward primary flow and secondary suction"))
    end
    state = ejector_state(c, inputs...)
    if state.opening < c.secondary_min || state.temperature <= 0
        throw(DomainError((state.opening, state.temperature), "insufficient secondary area or nonpositive temperature"))
    end
    return nothing
end

function ejector_transport!(residual, jacobian, c::EjectorG, view, point)
    rows = view.internals
    for j in 1:3
        power = junction_transport!(residual, jacobian, view, point, 3+j, 2j, 7)
        cols = (port_node(view, 2j-1), port_node(view, 2j), rows[j], rows[3+j], rows[7+j], rows[7])
        args = seed_duals((across(point, view, 2j-1), across(point, view, 2j), internal(point, view, j),
            power, internal(point, view, 7+j), internal(point, view, 7)))
        convection = gas_port_convection(c.fluid, c.areas_m2[j], args...)
        stamp_dual_rows!(residual, jacobian, (rows[3+j], rows[7+j]), cols, convection)
    end
    return nothing
end

ejector_transport!(residual, jacobian, c::EjectorMA, view, point) =
    junction_air_transport!(residual, jacobian, c, view, point, Val(3))

function evaluate!(residual, jacobian, c::FluidEjector, view, point, mode)
    stride = c isa EjectorMA ? 3 : 2
    rows = view.internals
    for j in 1:3
        junction_transport!(residual, jacobian, view, point, j, 1+(j-1)*stride, 2)
    end
    ejector_transport!(residual, jacobian, c, view, point)
    xa = stride == 3 ? port_node(view, 3) : 0
    xs = stride == 3 ? port_node(view, 9) : 0
    cols = (port_node(view, 1), port_node(view, 2), xa, port_node(view, 1+stride), port_node(view, 1+2stride),
        port_node(view, 2+2stride), xs, rows[end-1], rows[end])
    values = seed_duals(ejector_inputs(c, view, point))
    state = ejector_state(c, values...)
    for i in (1, 3)
        residual[rows[i]] += internal(point, view, i)
        add_jacobian!(jacobian, rows[i], rows[i], 1.0)
    end
    equations = (-state.primary, -state.secondary, values[8] - state.required, values[9] - state.gamma)
    stamp_dual_rows!(residual, jacobian, (rows[1], rows[3], rows[end-1], rows[end]), cols, equations)
    return nothing
end

const EJECTOR_KEYS = (area_throat=:throat_area_m2, area_ratio_nozzle=:nozzle_ratio, area_ratio_mixing=:chamber_ratio,
    min_area_ratio_secondary=:minimum_secondary_ratio, loss_primary=:primary_efficiency, loss_secondary=:secondary_efficiency,
    loss_expansion=:expansion_efficiency, loss_mixing=:mixing_efficiency, area_A=:area_A_m2, area_B=:area_B_m2,
    area_S=:area_S_m2)
register_network_component!("ejector_g", EjectorG, EJECTOR_KEYS)
register_network_component!("ejector_ma", EjectorMA, EJECTOR_KEYS)
