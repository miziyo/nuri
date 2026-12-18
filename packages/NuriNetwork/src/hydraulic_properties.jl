# 유압 (Hydraulic) 분야의 유체 물성, 사용자 유체 블록, 순간 체적 탄성 계수를 정의한다.

# 유압 식이 쓰는 대기 압력 p_atm [Pa]이다. 유압 분야의 압력은 계기 압력 (p − p_atm)이다.
const HYDRAULIC_ATMOSPHERIC_PRESSURE_PA = 101325.0

"""
    HydraulicFluid(; density_kg_m3=961.8732, kinematic_viscosity_m2_s=7.128305e-6, bulk_modulus_Pa=0.8e9,
        air_fraction=0.005)

유압 유체의 물성이다. 기본 밀도와 동점성 계수는 Simscape 유압 기본 유체 (Skydrol LD-4, 60 °C) 값이다. 밀도 ρ [kg/m³]와 동점성 계수 ν [m²/s]는 압력에 무관하다.
β [Pa]는 공기가 없을 때의 체적 탄성 계수, α는 갇힌 공기의 상대 양이다.
검사: ρ, ν, β > 0, 0 ≤ α < 1.
"""
struct HydraulicFluid
    density_kg_m3::Float64
    kinematic_viscosity_m2_s::Float64
    bulk_modulus_Pa::Float64
    air_fraction::Float64
end

function HydraulicFluid(; density_kg_m3=961.8732, kinematic_viscosity_m2_s=7.128305e-6, bulk_modulus_Pa=0.8e9,
        air_fraction=0.005)
    density_kg_m3 = positive_liquid_parameter(density_kg_m3, :density_kg_m3)
    kinematic_viscosity_m2_s = positive_liquid_parameter(kinematic_viscosity_m2_s, :kinematic_viscosity_m2_s)
    bulk_modulus_Pa = positive_liquid_parameter(bulk_modulus_Pa, :bulk_modulus_Pa)
    air_fraction = liquid_parameter(air_fraction, :air_fraction)
    if air_fraction < 0 || air_fraction >= 1
        throw(ArgumentError("air_fraction must be in [0, 1)"))
    end
    return HydraulicFluid(density_kg_m3, kinematic_viscosity_m2_s, bulk_modulus_Pa, air_fraction)
end

const DEFAULT_HYDRAULIC_FLUID = HydraulicFluid()

has_domain_parameters(::Type{Hydraulic}) = true
default_domain_parameters(::Type{Hydraulic}) = DEFAULT_HYDRAULIC_FLUID

"""
    CustomHydraulicFluid(; density_kg_m3=850, kinematic_viscosity_m2_s=18e-6, bulk_modulus_Pa=0.8e9,
        air_fraction=0.005)

포트 하나 (유량 0)로 연결 묶음의 유압 유체 물성 (`HydraulicFluid`)을 정한다.
기본값은 Simscape Custom Hydraulic Fluid 블록 기본값이다. 묶음에 이 블록이 없으면 `HydraulicFluid()`를 쓴다.
"""
struct CustomHydraulicFluid <: Component
    fluid::HydraulicFluid
end

function CustomHydraulicFluid(; density_kg_m3=850, kinematic_viscosity_m2_s=18e-6, bulk_modulus_Pa=0.8e9,
        air_fraction=0.005)
    fluid = HydraulicFluid(; density_kg_m3, kinematic_viscosity_m2_s, bulk_modulus_Pa, air_fraction)
    return CustomHydraulicFluid(fluid)
end

port_domains(::CustomHydraulicFluid) = (Hydraulic,)
evaluate!(residual, jacobian, ::CustomHydraulicFluid, view, point, mode) = nothing
domain_parameter_source(component::CustomHydraulicFluid) = component.fluid

"""
    hydraulic_bulk_modulus(fluid, pressure_Pa, specific_heat_ratio)

계기 압력 p [Pa]에서 갇힌 공기를 포함한 순간 체적 탄성 계수 [Pa]를 반환한다.

    p_abs = p_atm + p,  n = (p_atm/p_abs)^(1/k)
    β_inst = β (1 + α n)/(1 + α n β/(k p_abs))

k는 공기의 비열비다. p_abs가 1 Pa 아래이면 1 Pa에서 계산한다.
"""
function hydraulic_bulk_modulus(fluid::HydraulicFluid, pressure_Pa, specific_heat_ratio)
    absolute_Pa = max(HYDRAULIC_ATMOSPHERIC_PRESSURE_PA + pressure_Pa, 1.0)
    # 공기 부피의 상대 크기 n = (p_atm/p_abs)^(1/k).
    air_ratio = (HYDRAULIC_ATMOSPHERIC_PRESSURE_PA / absolute_Pa)^(1 / specific_heat_ratio)
    numerator = 1 + fluid.air_fraction * air_ratio
    # 공기의 압축률 1/(k p_abs)를 액체 압축률 1/β와 섞는다.
    denominator = 1 + fluid.air_fraction * air_ratio * fluid.bulk_modulus_Pa / (specific_heat_ratio * absolute_Pa)
    return fluid.bulk_modulus_Pa * numerator / denominator
end

# 공기의 비열비 k를 검사한다. 체적실마다 상한이 다르다 (가변 체적실과 피스톤 체적실은 k < 2).
function specific_heat_ratio_parameter(value, upper_bound)
    ratio = liquid_parameter(value, :specific_heat_ratio)
    if ratio < 1
        throw(ArgumentError("specific_heat_ratio must be at least 1"))
    end
    if ratio >= upper_bound
        throw(ArgumentError("specific_heat_ratio must be below $upper_bound"))
    end
    return ratio
end
