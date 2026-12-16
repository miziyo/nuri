# 기체 분야의 물성 (완전 기체)과 Gas Properties (G) 블록을 정의한다.
# 물성 함수는 실수와 이중수 (`LocalDual`)를 모두 받는다. 이중수를 넣으면 편미분이 함께 나온다.

"""
    GasModel

기체 물성 모델의 추상 타입이다. 물성 함수 `gas_density`, `gas_enthalpy`, `gas_sound_speed`,
`gas_entropy`, `gas_specific_heat`, `gas_dynamic_viscosity`, `gas_conductivity`가 모델마다 디스패치한다.
"""
abstract type GasModel end

"""
    PerfectGas(gas_constant_J_kgK, compressibility_factor, reference_temperature_K, reference_enthalpy_J_kg,
        specific_heat_J_kgK, specific_heat_volume_J_kgK, dynamic_viscosity_Pa_s, thermal_conductivity_W_mK)

완전 기체다. Z R = 압축 인자 × 비기체 상수, c_p, c_v, μ, k는 상수다.
- 밀도: ρ = p/(Z R T) (로그 보호, `protected_log`),
- 엔탈피: h = h_ref + c_p (T − T_ref),
- 음속: a = √(c_p/c_v · Z R T),
- 엔트로피: s = c_p ln T − Z R ln p (기준점은 센서가 맞춘다).
"""
struct PerfectGas <: GasModel
    gas_constant_J_kgK::Float64
    compressibility_factor::Float64
    reference_temperature_K::Float64
    reference_enthalpy_J_kg::Float64
    specific_heat_J_kgK::Float64
    specific_heat_volume_J_kgK::Float64
    dynamic_viscosity_Pa_s::Float64
    thermal_conductivity_W_mK::Float64
end

"""
    GasProperties(model, minimum_temperature_K, maximum_temperature_K, minimum_pressure_Pa, maximum_pressure_Pa,
        atmospheric_temperature_K, atmospheric_pressure_Pa, reversal_mach)

기체 연결 묶음이 공유하는 물성이다. 물성 모델, 유효 범위, 대기 상태 (저장조 기본값, 계기 압력),
역류 문턱 Mach 수 (포트 대류의 ṁ_rev = Mach_rev ρ a S)를 가진다.
"""
struct GasProperties{M <: GasModel}
    model::M
    minimum_temperature_K::Float64
    maximum_temperature_K::Float64
    minimum_pressure_Pa::Float64
    maximum_pressure_Pa::Float64
    atmospheric_temperature_K::Float64
    atmospheric_pressure_Pa::Float64
    reversal_mach::Float64
end

# 위쪽 한계는 +∞를 허용한다 (Simscape 기본값 T_max = p_max = ∞).
function upper_limit_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a real number"))
    end
    parameter = Float64(value)
    if isnan(parameter) || parameter == -Inf
        throw(ArgumentError("$name must be a number or +Inf"))
    end
    return parameter
end

"""
    GasProperties(; gas_constant_J_kgK=287, compressibility_factor=1, reference_temperature_K=293.15,
        reference_enthalpy_J_kg=420e3, specific_heat_J_kgK=1000, dynamic_viscosity_Pa_s=18e-6,
        thermal_conductivity_W_mK=0.026, minimum_temperature_K=1, maximum_temperature_K=Inf,
        minimum_pressure_Pa=1, maximum_pressure_Pa=Inf, atmospheric_temperature_K=293.15,
        atmospheric_pressure_Pa=101325, reversal_mach=1e-3)

Gas Properties (G) 블록의 완전 기체 물성이다. c_v = c_p − Z R다.
검사: R, Z, μ, k, T_min, p_min, T_atm, Mach_rev > 0; c_p > Z R; T_max > T_min; p_max > p_min;
p_min ≤ p_atm ≤ p_max.
"""
function GasProperties(; gas_constant_J_kgK=287, compressibility_factor=1, reference_temperature_K=293.15,
        reference_enthalpy_J_kg=420e3, specific_heat_J_kgK=1000, dynamic_viscosity_Pa_s=18e-6,
        thermal_conductivity_W_mK=0.026, minimum_temperature_K=1, maximum_temperature_K=Inf,
        minimum_pressure_Pa=1, maximum_pressure_Pa=Inf, atmospheric_temperature_K=293.15,
        atmospheric_pressure_Pa=101325, reversal_mach=1e-3)
    gas_constant = positive_liquid_parameter(gas_constant_J_kgK, :gas_constant_J_kgK)
    compressibility = positive_liquid_parameter(compressibility_factor, :compressibility_factor)
    reference_temperature = positive_liquid_parameter(reference_temperature_K, :reference_temperature_K)
    reference_enthalpy = liquid_parameter(reference_enthalpy_J_kg, :reference_enthalpy_J_kg)
    specific_heat = positive_liquid_parameter(specific_heat_J_kgK, :specific_heat_J_kgK)
    viscosity = positive_liquid_parameter(dynamic_viscosity_Pa_s, :dynamic_viscosity_Pa_s)
    conductivity = positive_liquid_parameter(thermal_conductivity_W_mK, :thermal_conductivity_W_mK)
    minimum_temperature = positive_liquid_parameter(minimum_temperature_K, :minimum_temperature_K)
    maximum_temperature = upper_limit_parameter(maximum_temperature_K, :maximum_temperature_K)
    minimum_pressure = positive_liquid_parameter(minimum_pressure_Pa, :minimum_pressure_Pa)
    maximum_pressure = upper_limit_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    atmospheric_temperature = positive_liquid_parameter(atmospheric_temperature_K, :atmospheric_temperature_K)
    atmospheric_pressure = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    reversal = positive_liquid_parameter(reversal_mach, :reversal_mach)
    specific_gas_constant = compressibility * gas_constant
    if specific_heat <= specific_gas_constant
        throw(ArgumentError("specific_heat_J_kgK must exceed compressibility_factor * gas_constant_J_kgK"))
    end
    if maximum_temperature <= minimum_temperature
        throw(ArgumentError("maximum_temperature_K must exceed minimum_temperature_K"))
    end
    if maximum_pressure <= minimum_pressure
        throw(ArgumentError("maximum_pressure_Pa must exceed minimum_pressure_Pa"))
    end
    if atmospheric_pressure < minimum_pressure || atmospheric_pressure > maximum_pressure
        throw(ArgumentError("atmospheric_pressure_Pa must lie between minimum and maximum pressure"))
    end
    model = PerfectGas(gas_constant, compressibility, reference_temperature, reference_enthalpy, specific_heat,
        specific_heat - specific_gas_constant, viscosity, conductivity)
    return GasProperties(model, minimum_temperature, maximum_temperature, minimum_pressure, maximum_pressure,
        atmospheric_temperature, atmospheric_pressure, reversal)
end

"""
    DEFAULT_GAS

Gas Properties (G) 블록이 없는 기체 연결 묶음의 물성이다. Simscape 기체 영역의 기본 공기와 같다:
R 287 J/(kg·K), Z 1, T_ref 293.15 K, h_ref 420 kJ/kg, c_p 1000 J/(kg·K), c_v 713 J/(kg·K),
μ 18 µPa·s, k 26 mW/(m·K), T_min 1 K, p_min 1 Pa, T_atm 293.15 K, p_atm 101325 Pa, Mach_rev 0.001.
"""
const DEFAULT_GAS = GasProperties()

has_domain_parameters(::Type{Gas}) = true
default_domain_parameters(::Type{Gas}) = DEFAULT_GAS

"""
    protected_log(x)

Simscape `logProtected(x, 1)`과 같은 로그다: x ≥ 1이면 ln x, x < 1이면 x − 1.
x = 1에서 값과 기울기가 이어지고 x ≤ 0에서도 값이 있다 (Newton 반복 중의 음수 압력, 기준 절점의 T = 0).
"""
protected_log(x) = x >= 1 ? log(x) : x - 1

# Z R [J/(kg·K)].
specific_gas_constant(model::PerfectGas) = model.compressibility_factor * model.gas_constant_J_kgK

"""
    gas_density(gas, T, p)

밀도 ρ = exp(ln* p − ln(Z R) − ln* T) [kg/m³]다 (ln*은 `protected_log`, p [Pa], T [K]).
p ≥ 1 Pa, T ≥ 1 K에서 ρ = p/(Z R T)다.
"""
gas_density(gas::GasProperties, T, p) = gas_density(gas.model, T, p)
gas_density(model::PerfectGas, T, p) = exp(protected_log(p) - log(specific_gas_constant(model)) - protected_log(T))

"""
    gas_enthalpy(gas, T)

비엔탈피 h = h_ref + c_p (T − T_ref) [J/kg]다.
"""
gas_enthalpy(gas::GasProperties, T) = gas_enthalpy(gas.model, T)
gas_enthalpy(model::PerfectGas, T) =
    model.reference_enthalpy_J_kg + model.specific_heat_J_kgK * (T - model.reference_temperature_K)

"""
    gas_sound_speed(gas, T)

음속 a = √(c_p/c_v · Z R · max(T, T_min)) [m/s]다.
"""
function gas_sound_speed(gas::GasProperties, T)
    model = gas.model
    limited_T = T >= gas.minimum_temperature_K ? T : convert(typeof(T), gas.minimum_temperature_K)
    heat_ratio = model.specific_heat_J_kgK / model.specific_heat_volume_J_kgK
    return sqrt(heat_ratio * specific_gas_constant(model) * limited_T)
end

"""
    gas_entropy(gas, T, p)

비엔트로피 s = c_p ln* T − Z R ln* p [J/(kg·K)]다 (기준점은 상수만큼 다르다).
"""
gas_entropy(gas::GasProperties, T, p) =
    gas.model.specific_heat_J_kgK * protected_log(T) - specific_gas_constant(gas.model) * protected_log(p)

"""
    gas_specific_heat(gas)

정압 비열 c_p [J/(kg·K)]다. 엔탈피 꼴 식의 행을 이 값으로 나눈다.
"""
gas_specific_heat(gas::GasProperties) = gas.model.specific_heat_J_kgK

"""
    gas_dynamic_viscosity(gas)

점성 계수 μ [Pa·s]다 (완전 기체는 상수).
"""
gas_dynamic_viscosity(gas::GasProperties) = gas.model.dynamic_viscosity_Pa_s

"""
    gas_conductivity(gas)

열전도도 k [W/(m·K)]다 (완전 기체는 상수).
"""
gas_conductivity(gas::GasProperties) = gas.model.thermal_conductivity_W_mK

"""
    GasPropertiesG(; keywords...)

포트 A의 기체 연결 묶음에 물성 `GasProperties(; keywords...)`를 제공한다. 유량은 0이다.
같은 기체 절점과 부품을 따라 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct GasPropertiesG <: Component
    gas::GasProperties{PerfectGas}
end

GasPropertiesG(; keywords...) = GasPropertiesG(GasProperties(; keywords...))

port_domains(::GasPropertiesG) = (Gas, GasEnergy)
port_node_suffixes(::GasPropertiesG) = ("", THERMAL_LIQUID_ENERGY_SUFFIX)
evaluate!(residual, jacobian, ::GasPropertiesG, view, point, mode) = nothing
domain_parameter_source(component::GasPropertiesG) = component.gas
