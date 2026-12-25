# 기체 분야의 물성 (완전 기체, 표로 주는 반완전 기체와 실제 기체)과 Gas Properties (G) 블록을 정의한다.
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

include("gas_table_models.jl")

"""
    GasProperties(model, enthalpy_scale_J_kgK, minimum_temperature_K, maximum_temperature_K, minimum_pressure_Pa, maximum_pressure_Pa,
        atmospheric_temperature_K, atmospheric_pressure_Pa, reversal_mach)

기체 연결 묶음이 공유하는 물성이다. 물성 모델, 유효 범위, 대기 상태 (저장조 기본값, 계기 압력),
역류 문턱 Mach 수 (포트 대류의 ṁ_rev = Mach_rev ρ a S)를 가진다. `enthalpy_scale_J_kgK`는 대기 상태의 c_p이고,
엔탈피 꼴 식의 행을 온도 단위로 맞추는 데 쓴다 (`gas_enthalpy_scale`).
"""
struct GasProperties
    model::Union{PerfectGas, SemiperfectGas, RealGas}
    enthalpy_scale_J_kgK::Float64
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
        atmospheric_pressure_Pa=101325, reversal_mach=1e-3, gas_model=:perfect, temperatures_K, …)

Gas Properties (G) 블록의 물성이다. 기본은 완전 기체이고 c_v = c_p − Z R다.
`gas_model=:semiperfect`는 R, Z와 온도 표 (`SemiperfectGas`의 키워드), `:real`은 온도·압력 표 (`RealGas`의 키워드)를
받는다. 이때 유효 범위를 적지 않으면 표의 범위를 쓴다 (반완전 기체의 압력은 1 Pa부터 ∞까지).
검사: R, Z, μ, k, T_min, p_min, T_atm, Mach_rev > 0; c_p > Z R; T_max > T_min; p_max > p_min;
p_min ≤ p_atm ≤ p_max.
"""
function GasProperties(; gas_model=:perfect, gas_constant_J_kgK=287, compressibility_factor=1, reference_temperature_K=293.15,
        reference_enthalpy_J_kg=420e3, specific_heat_J_kgK=1000, dynamic_viscosity_Pa_s=18e-6,
        thermal_conductivity_W_mK=0.026, minimum_temperature_K=nothing, maximum_temperature_K=nothing,
        minimum_pressure_Pa=nothing, maximum_pressure_Pa=nothing, atmospheric_temperature_K=293.15,
        atmospheric_pressure_Pa=101325, reversal_mach=1e-3, temperatures_K=nothing, pressures_Pa=nothing,
        enthalpies_J_kg=nothing, specific_heats_J_kgK=nothing, viscosities_Pa_s=nothing, conductivities_W_mK=nothing,
        densities_kg_m3=nothing, entropies_J_kgK=nothing, bulk_moduli_Pa=nothing, expansion_coefficients_1_K=nothing)
    atmospheric_temperature = positive_liquid_parameter(atmospheric_temperature_K, :atmospheric_temperature_K)
    atmospheric_pressure = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    reversal = positive_liquid_parameter(reversal_mach, :reversal_mach)
    column_tables = (; temperatures_K, enthalpies_J_kg, specific_heats_J_kgK, viscosities_Pa_s, conductivities_W_mK)
    pressure_tables = (; pressures_Pa, densities_kg_m3, entropies_J_kgK, bulk_moduli_Pa, expansion_coefficients_1_K)
    unused_tables = gas_model === :real ? (;) : gas_model === :semiperfect ? pressure_tables : merge(column_tables, pressure_tables)
    for (name, table) in pairs(unused_tables)
        if table !== nothing
            throw(ArgumentError("$name is not used with gas_model=:$gas_model"))
        end
    end
    needed_tables = gas_model === :real ? merge(column_tables, pressure_tables) : gas_model === :semiperfect ? column_tables : (;)
    for (name, table) in pairs(needed_tables)
        if table === nothing
            throw(ArgumentError("$name is needed with gas_model=:$gas_model"))
        end
    end
    if gas_model === :perfect
        model = perfect_gas_model(gas_constant_J_kgK, compressibility_factor, reference_temperature_K,
            reference_enthalpy_J_kg, specific_heat_J_kgK, dynamic_viscosity_Pa_s, thermal_conductivity_W_mK)
        limits = (1.0, Inf, 1.0, Inf)
    elseif gas_model === :semiperfect
        model = SemiperfectGas(; gas_constant_J_kgK=positive_liquid_parameter(gas_constant_J_kgK, :gas_constant_J_kgK),
            compressibility_factor=positive_liquid_parameter(compressibility_factor, :compressibility_factor), column_tables...)
        limits = (first(model.temperatures_K), last(model.temperatures_K), 1.0, Inf)
    elseif gas_model === :real
        model = RealGas(; column_tables..., pressure_tables...)
        limits = (first(model.temperatures_K), last(model.temperatures_K), first(model.pressures_Pa), last(model.pressures_Pa))
    else
        throw(ArgumentError("gas_model must be :perfect, :semiperfect or :real"))
    end
    minimum_temperature = positive_liquid_parameter(something(minimum_temperature_K, limits[1]), :minimum_temperature_K)
    maximum_temperature = upper_limit_parameter(something(maximum_temperature_K, limits[2]), :maximum_temperature_K)
    minimum_pressure = positive_liquid_parameter(something(minimum_pressure_Pa, limits[3]), :minimum_pressure_Pa)
    maximum_pressure = upper_limit_parameter(something(maximum_pressure_Pa, limits[4]), :maximum_pressure_Pa)
    if maximum_temperature <= minimum_temperature
        throw(ArgumentError("maximum_temperature_K must exceed minimum_temperature_K"))
    end
    if maximum_pressure <= minimum_pressure
        throw(ArgumentError("maximum_pressure_Pa must exceed minimum_pressure_Pa"))
    end
    if atmospheric_pressure < minimum_pressure || atmospheric_pressure > maximum_pressure
        throw(ArgumentError("atmospheric_pressure_Pa must lie between minimum and maximum pressure"))
    end
    enthalpy_scale = Float64(gas_specific_heat(model, atmospheric_temperature, atmospheric_pressure))
    return GasProperties(model, enthalpy_scale, minimum_temperature, maximum_temperature, minimum_pressure, maximum_pressure,
        atmospheric_temperature, atmospheric_pressure, reversal)
end

function perfect_gas_model(gas_constant_J_kgK, compressibility_factor, reference_temperature_K, reference_enthalpy_J_kg,
        specific_heat_J_kgK, dynamic_viscosity_Pa_s, thermal_conductivity_W_mK)
    gas_constant = positive_liquid_parameter(gas_constant_J_kgK, :gas_constant_J_kgK)
    compressibility = positive_liquid_parameter(compressibility_factor, :compressibility_factor)
    reference_temperature = positive_liquid_parameter(reference_temperature_K, :reference_temperature_K)
    reference_enthalpy = liquid_parameter(reference_enthalpy_J_kg, :reference_enthalpy_J_kg)
    specific_heat = positive_liquid_parameter(specific_heat_J_kgK, :specific_heat_J_kgK)
    viscosity = positive_liquid_parameter(dynamic_viscosity_Pa_s, :dynamic_viscosity_Pa_s)
    conductivity = positive_liquid_parameter(thermal_conductivity_W_mK, :thermal_conductivity_W_mK)
    specific_gas_constant = compressibility * gas_constant
    if specific_heat <= specific_gas_constant
        throw(ArgumentError("specific_heat_J_kgK must exceed compressibility_factor * gas_constant_J_kgK"))
    end
    return PerfectGas(gas_constant, compressibility, reference_temperature, reference_enthalpy, specific_heat,
        specific_heat - specific_gas_constant, viscosity, conductivity)
end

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
    perfect_gas(gas)

완전 기체 모델이다. 표로 준 기체이면 오류를 낸다 (완전 기체의 식으로만 만든 블록이 쓴다).
"""
function perfect_gas(gas::GasProperties)
    if !isa(gas.model, PerfectGas)
        throw(ArgumentError("this block supports only gas_model = \"perfect\""))
    end
    return gas.model
end

"""
    gas_enthalpy(gas, T, p)

비엔탈피 [J/kg]다. 완전 기체는 h = h_ref + c_p (T − T_ref)다. `gas_enthalpy(gas, T)`는 완전 기체만 받는다.
"""
gas_enthalpy(gas::GasProperties, T, p) = gas_enthalpy(gas.model, T, p)
gas_enthalpy(gas::GasProperties, T) = gas_enthalpy(perfect_gas(gas), T)
gas_enthalpy(model::PerfectGas, T, p) = gas_enthalpy(model, T)
gas_enthalpy(model::PerfectGas, T) =
    model.reference_enthalpy_J_kg + model.specific_heat_J_kgK * (T - model.reference_temperature_K)

"""
    gas_sound_speed(gas, T, p)

음속 [m/s]다. 완전 기체는 a = √(c_p/c_v · Z R · T)다. T가 T_min보다 낮으면 T_min을 쓴다.
`gas_sound_speed(gas, T)`는 완전 기체만 받는다.
"""
function gas_sound_speed(gas::GasProperties, T, p)
    limited_T = T >= gas.minimum_temperature_K ? T : convert(typeof(T), gas.minimum_temperature_K)
    return gas_sound_speed(gas.model, limited_T, p)
end
function gas_sound_speed(gas::GasProperties, T)
    perfect_gas(gas)
    return gas_sound_speed(gas, T, gas.atmospheric_pressure_Pa)
end
gas_sound_speed(model::PerfectGas, T, p) =
    sqrt(model.specific_heat_J_kgK / model.specific_heat_volume_J_kgK * specific_gas_constant(model) * T)

"""
    gas_entropy(gas, T, p)

비엔트로피 [J/(kg·K)]다. 완전 기체는 s = c_p ln* T − Z R ln* p다 (기준점은 상수만큼 다르다).
"""
gas_entropy(gas::GasProperties, T, p) = gas_entropy(gas.model, T, p)
gas_entropy(model::PerfectGas, T, p) =
    model.specific_heat_J_kgK * protected_log(T) - specific_gas_constant(model) * protected_log(p)

"""
    gas_enthalpy_scale(gas)

대기 상태의 정압 비열 [J/(kg·K)]이다. 엔탈피 꼴 식의 행을 이 값으로 나눠 온도 단위로 맞춘다. 해는 바뀌지 않는다.
"""
gas_enthalpy_scale(gas::GasProperties) = gas.enthalpy_scale_J_kgK

"""
    gas_specific_heat(gas, T, p)

정압 비열 c_p [J/(kg·K)]다. `gas_specific_heat(gas)`는 완전 기체의 상수다.
"""
gas_specific_heat(gas::GasProperties, T, p) = gas_specific_heat(gas.model, T, p)
gas_specific_heat(gas::GasProperties) = perfect_gas(gas).specific_heat_J_kgK
gas_specific_heat(model::PerfectGas, T, p) = model.specific_heat_J_kgK

"""
    gas_dynamic_viscosity(gas, T, p)

점성 계수 μ [Pa·s]다. `gas_dynamic_viscosity(gas)`는 완전 기체의 상수다.
"""
gas_dynamic_viscosity(gas::GasProperties, T, p) = gas_dynamic_viscosity(gas.model, T, p)
gas_dynamic_viscosity(gas::GasProperties) = perfect_gas(gas).dynamic_viscosity_Pa_s
gas_dynamic_viscosity(model::PerfectGas, T, p) = model.dynamic_viscosity_Pa_s

"""
    gas_conductivity(gas, T, p)

열전도도 k [W/(m·K)]다. `gas_conductivity(gas)`는 완전 기체의 상수다.
"""
gas_conductivity(gas::GasProperties, T, p) = gas_conductivity(gas.model, T, p)
gas_conductivity(gas::GasProperties) = perfect_gas(gas).thermal_conductivity_W_mK
gas_conductivity(model::PerfectGas, T, p) = model.thermal_conductivity_W_mK

"""
    gas_prandtl(gas, T, p)

Prandtl 수 Pr = c_p μ/k다.
"""
gas_prandtl(gas::GasProperties, T, p) = gas_prandtl(gas.model, T, p)
gas_prandtl(model::PerfectGas, T, p) =
    model.specific_heat_J_kgK * model.dynamic_viscosity_Pa_s / model.thermal_conductivity_W_mK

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
    GasPropertiesG(; keywords...)

포트 A의 기체 연결 묶음에 물성 `GasProperties(; keywords...)`를 제공한다. 유량은 0이다.
같은 기체 절점과 부품을 따라 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct GasPropertiesG <: Component
    gas::GasProperties
end

GasPropertiesG(; keywords...) = GasPropertiesG(GasProperties(; keywords...))

port_domains(::GasPropertiesG) = (Gas, GasEnergy)
port_node_suffixes(::GasPropertiesG) = ("", THERMAL_LIQUID_ENERGY_SUFFIX)
evaluate!(residual, jacobian, ::GasPropertiesG, view, point, mode) = nothing
domain_parameter_source(component::GasPropertiesG) = component.gas
