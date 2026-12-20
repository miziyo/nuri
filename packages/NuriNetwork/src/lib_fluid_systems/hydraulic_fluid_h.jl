# 505c 일정 온도의 유압 유체. 각 물성은 회로 초기화에서 한 번만 정한다.
include("hydraulic_fluid_fit.jl")

@inline function hydraulic_chebyshev(coefficients, x)
    # Clenshaw 점화식. 첫 항은 이미 절반을 취한 값이다.
    a = 0.0
    b = 0.0
    for k in length(coefficients):-1:2
        a, b = 2 * x * a - b + coefficients[k], a
    end
    return x * a - b + coefficients[1]
end

"""
    PredefinedHydraulicFluidH(; fluid=:skydrol_ld_4, system_temperature_K=333.15,
        air_fraction=0.005, viscosity_factor=1)

Hydraulic 접속망의 밀도 [kg/m³], 동점도 [m²/s], 순수 액체의 체적 탄성 계수 [Pa]를 정한다.
24종의 274.15~372.15 K 물성 근사에 공기 부피비와 점도 보정 계수 0.5~1.5를 적용한다.
예를 들어 물은 :water, ISO VG 46은 :iso_vg_46이다. 범위 밖 온도는 외삽하지 않는다.
"""
struct PredefinedHydraulicFluidH <: Component
    fluid::HydraulicFluid
end

function PredefinedHydraulicFluidH(; fluid=:skydrol_ld_4, system_temperature_K=333.15, air_fraction=0.005,
        viscosity_factor=1)
    name = liquid_choice(fluid, :fluid, keys(HYDRAULIC_FLUID_COEFFICIENTS))
    temperature = liquid_parameter(system_temperature_K, :system_temperature_K)
    factor = liquid_parameter(viscosity_factor, :viscosity_factor)
    if temperature < 274.15 || temperature > 372.15
        throw(ArgumentError("system_temperature_K must be in [274.15, 372.15]"))
    end
    if factor < 0.5 || factor > 1.5
        throw(ArgumentError("viscosity_factor must be in [0.5, 1.5]"))
    end
    x = (temperature - 323.15) / 49
    log_nu, rho, bulk = getproperty(HYDRAULIC_FLUID_COEFFICIENTS, name)
    props = HydraulicFluid(; density_kg_m3=hydraulic_chebyshev(rho, x),
        kinematic_viscosity_m2_s=factor * exp(hydraulic_chebyshev(log_nu, x)),
        bulk_modulus_Pa=hydraulic_chebyshev(bulk, x), air_fraction)
    return PredefinedHydraulicFluidH(props)
end

port_domains(::PredefinedHydraulicFluidH) = (Hydraulic,)
evaluate!(residual, jacobian, ::PredefinedHydraulicFluidH, view, point, mode) = nothing
domain_parameter_source(c::PredefinedHydraulicFluidH) = c.fluid

function component_outputs!(outputs, ::PredefinedHydraulicFluidH, view, point, mode)
    pressure = across(point, view, 1)
    if !isfinite(pressure) || pressure <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        throw(DomainError(pressure, "Hydraulic Fluid requires positive absolute pressure"))
    end
    return nothing
end

register_network_component!("hydraulic_fluid_h", PredefinedHydraulicFluidH,
    (SelFluid=:fluid, SysTemp=:system_temperature_K, TrapAir=:air_fraction, ViscDerFactor=:viscosity_factor);
    symbol_keywords=(:fluid,))
