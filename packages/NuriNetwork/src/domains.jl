# 절점에서 공유하는 위치량과 보존하는 흐름량의 분야를 구분한다.

"""
    Domain

절점에 위치량 e를 하나 두고 흐름량의 보존식 Σq = 0을 적용하는 물리 분야다.
"""
abstract type Domain end

"""
    Electrical

위치량 e = 전위 [V], 흐름량 q = 전류 [A]인 분야다.
"""
struct Electrical <: Domain end

"""
    MechanicalTranslational

위치량 e = 속도 [m/s], 흐름량 q = 힘 [N]인 직선 운동 분야다.
"""
struct MechanicalTranslational <: Domain end

"""
    MechanicalTranslationalPB

위치 x [m]의 시간 미분 dx/dt = v [m/s]를 위치량으로, 힘 F [N]을 흐름량으로 쓰는 병진 분야다.
공칭 속도는 0 m/s다. ground에서는 x = v = 0이고 시작 변위는 s = x(0) [m]다.
"""
struct MechanicalTranslationalPB <: Domain end

"""
    MechanicalRotational

위치량 e = 각속도 [rad/s], 흐름량 q = 토크 [N·m]인 회전 운동 분야다.
"""
struct MechanicalRotational <: Domain end

"""
    MechanicalRotationalAB

각도 θ [rad]의 시간 미분 dθ/dt = ω [rad/s]를 위치량으로, 토크 τ [N·m]를 흐름량으로 쓰는 회전 분야다.
절점의 공칭 각속도는 0 rad/s다.
"""
struct MechanicalRotationalAB <: Domain end

"""
    has_displacement(domain::Type{<:Domain})

시작 변위 s를 두고 s_b − s_a = d 연결을 허용하는 분야이면 true를 반환한다.
기본값은 false다. 각도 기반 회전 분야에서는 s = θ(0) [rad], 위치 기반 병진 분야에서는 s = x(0) [m]다.
"""
has_displacement(::Type{<:Domain}) = false
has_displacement(::Type{MechanicalRotationalAB}) = true
has_displacement(::Type{MechanicalTranslationalPB}) = true

"""
    Thermal

위치량 e = 온도 [K], 흐름량 q = 열유량 [W]인 분야다.
"""
struct Thermal <: Domain end

"""
    Magnetic

위치량 e = 기자력 [A], 흐름량 q = 자속 [Wb]인 분야다.
"""
struct Magnetic <: Domain end

"""
    IsothermalLiquid

위치량 e = 절대 압력 p [Pa], 흐름량 q = 질량 유량 ṁ [kg/s]인 등온 액체 분야다.
연결 묶음마다 액체 물성 (`IsothermalLiquidFluid`)을 공유한다. 압력은 절대값이므로
기준 절점 (p = 0 Pa)에 잇지 않는다. 공칭 압력은 101325 Pa다.
"""
struct IsothermalLiquid <: Domain end

"""
    Hydraulic

위치량 e = 계기 압력 p [Pa], 흐름량 q = 부피 유량 [m³/s]인 유압 분야다.
연결 묶음마다 유압 유체 물성 (`HydraulicFluid`)을 공유한다. 기준 절점은 p = 0 (대기 압력)이다.
"""
struct Hydraulic <: Domain end

"""
    ThermalLiquid

열액체 분야의 질량 쪽이다. 위치량 e = 절대 압력 p [Pa], 흐름량 q = 질량 유량 ṁ [kg/s]다.
열액체 포트 하나는 이 분야의 절점과 에너지 쪽 (`ThermalLiquidEnergy`)의 짝 절점을 함께 쓴다.
연결 묶음마다 열액체 물성 (`ThermalLiquidFluid`)을 공유한다. 공칭 압력은 101325 Pa다.
"""
struct ThermalLiquid <: Domain end

"""
    ThermalLiquidEnergy

열액체 분야의 에너지 쪽이다. 위치량 e = 온도 T [K], 흐름량 q = 에너지 유량 Φ [W]다.
절점 이름은 질량 쪽 절점 이름에 `THERMAL_LIQUID_ENERGY_SUFFIX`를 붙인 것이다. 공칭 온도는 293.15 K다.
"""
struct ThermalLiquidEnergy <: Domain end

"""
    Gas

기체 분야의 질량 쪽이다. 위치량 e = 절대 압력 p [Pa], 흐름량 q = 질량 유량 ṁ [kg/s]다.
기체 포트 하나는 이 분야의 절점과 에너지 쪽 (`GasEnergy`)의 짝 절점을 함께 쓴다.
연결 묶음마다 기체 물성 (`GasProperties`)을 공유한다. 공칭 압력은 101325 Pa다.
"""
struct Gas <: Domain end

"""
    GasEnergy

기체 분야의 에너지 쪽이다. 위치량 e = 온도 T [K], 흐름량 q = 에너지 유량 Φ [W]다.
절점 이름은 질량 쪽 절점 이름에 `THERMAL_LIQUID_ENERGY_SUFFIX` ("#T")를 붙인 것이다. 공칭 온도는 293.15 K다.
"""
struct GasEnergy <: Domain end

"""
    THERMAL_LIQUID_ENERGY_SUFFIX

열액체 포트의 에너지 짝 절점 이름에 붙이는 꼬리 "#T"다. 사용자 절점 `n1`의 짝 절점은 `n1#T`이고
위치량은 온도 T [K], 흐름량은 에너지 유량 Φ [W]다. 기체 포트도 같은 꼬리를 쓴다. 사용자 절점 이름은 이 꼬리로 끝날 수 없다.
"""
const THERMAL_LIQUID_ENERGY_SUFFIX = "#T"

"""
    MoistAir

습공기 분야의 질량 쪽이다. 위치량 e = 절대 압력 p [Pa], 흐름량 q = 질량 유량 ṁ [kg/s]다.
습공기 포트 하나는 이 절점, 에너지 쪽 (`MoistAirEnergy`, 꼬리 "#T")의 짝 절점,
수증기 쪽 (`MoistAirWater`, 꼬리 "#W")의 짝 절점을 함께 쓴다.
연결 묶음마다 습공기 물성 (`MoistAirProperties`)을 공유한다. 공칭 압력은 101325 Pa다.
"""
struct MoistAir <: Domain end

"""
    MoistAirEnergy

습공기 분야의 에너지 쪽이다. 위치량 e = 온도 T [K], 흐름량 q = 에너지 유량 Φ [W]다. 공칭 온도는 293.15 K다.
"""
struct MoistAirEnergy <: Domain end

"""
    MoistAirWater

습공기 분야의 수증기 쪽이다. 위치량 e = 비습도 x_w [-] (수증기 질량 분율), 흐름량 q = 수증기 질량 유량 ṁ_w [kg/s]다.
공칭 비습도는 0.005다.
"""
struct MoistAirWater <: Domain end

"""
    MoistAirSourceEnergy

습공기 습기·미량 기체 원천 포트 (S)의 에너지 쪽이다. 위치량 e = 온도 T [K], 흐름량 q = 에너지 유량 Φ [W]다.
S 포트는 압력 절점이 없다. 사용자 절점 `s`가 이 쪽이고 수증기 쪽은 짝 절점 `s#W` (`MoistAirSourceWater`)다.
물성 (`MoistAirProperties`)은 S 포트를 가진 체적실의 습공기 연결 묶음에서 온다 (`parameter_domain`).
공칭 온도는 293.15 K다.
"""
struct MoistAirSourceEnergy <: Domain end

"""
    MoistAirSourceWater

습공기 원천 포트 (S)의 수증기 쪽이다. 위치량 e = 비습도 x_w [-], 흐름량 q = 수증기 질량 유량 ṁ_w [kg/s]다.
공칭 비습도는 0.005다.
"""
struct MoistAirSourceWater <: Domain end

"""
    MOIST_AIR_WATER_SUFFIX

습공기 포트의 수증기 짝 절점 이름에 붙이는 꼬리 "#W"다. 사용자 절점 `n1`의 짝 절점은 `n1#W`다.
사용자 절점 이름은 이 꼬리로 끝날 수 없다.
"""
const MOIST_AIR_WATER_SUFFIX = "#W"

# 혼합 습공기 포트의 미량 기체와 물방울 짝 절점의 꼬리다 (moist_air_mixture 폴더).
const MOIST_AIR_TRACE_GAS_SUFFIX = "#G"
const MOIST_AIR_DROPLET_SUFFIX = "#D"

"""
    TwoPhase

2상 유체 분야의 질량 쪽이다. 위치량 e = 절대 압력 p [Pa], 흐름량 q = 질량 유량 ṁ [kg/s]다.
2상 유체 포트 하나는 이 절점과 에너지 쪽 (`TwoPhaseEnergy`, 꼬리 "#U")의 짝 절점을 함께 쓴다.
연결 묶음마다 2상 유체 물성 (`TwoPhaseFluid`)을 공유한다. 공칭 압력은 101325 Pa다.
"""
struct TwoPhase <: Domain end

"""
    TwoPhaseEnergy

2상 유체 분야의 에너지 쪽이다. 위치량 e = 비내부 에너지 u [J/kg], 흐름량 q = 에너지 유량 Φ [W]다.
공칭 내부 에너지는 1.5e6 J/kg이다 (Simscape 분야의 기본값).
"""
struct TwoPhaseEnergy <: Domain end

"""
    TWO_PHASE_ENERGY_SUFFIX

2상 유체 포트의 에너지 짝 절점 이름에 붙이는 꼬리 "#U"다. 사용자 절점 `n1`의 짝 절점은 `n1#U`다.
사용자 절점 이름은 이 꼬리로 끝날 수 없다.
"""
const TWO_PHASE_ENERGY_SUFFIX = "#U"

# 진공 투자율 μ₀ [Wb/(m·A)]이다.
const MAGNETIC_CONSTANT_WB_M_A = 4π * 1e-7

"""
    nominal_across(domain)

F(z;x,u,t) = 0을 풀 때 절점 위치량 e의 시작값을 반환한다.
열 분야와 열액체·기체 에너지 쪽은 293.15 K, 등온 액체와 열액체·기체 질량 쪽은 101325 Pa이고 기본값은 0이다.
"""
nominal_across(::Type{<:Domain}) = 0.0
nominal_across(::Type{Thermal}) = 293.15
nominal_across(::Type{IsothermalLiquid}) = 101325.0
nominal_across(::Type{ThermalLiquid}) = 101325.0
nominal_across(::Type{ThermalLiquidEnergy}) = 293.15
nominal_across(::Type{Gas}) = 101325.0
nominal_across(::Type{GasEnergy}) = 293.15
nominal_across(::Type{MoistAir}) = 101325.0
nominal_across(::Type{MoistAirEnergy}) = 293.15
nominal_across(::Type{MoistAirWater}) = 0.005
nominal_across(::Type{MoistAirSourceEnergy}) = 293.15
nominal_across(::Type{TwoPhase}) = 101325.0
nominal_across(::Type{TwoPhaseEnergy}) = 1.5e6
nominal_across(::Type{MoistAirSourceWater}) = 0.005
