# 작업 311v: Nonlinear Transformer, Three-Winding Nonlinear Transformer (자화 인덕턴스 포화). 합성 부품이다.
#
# 식 출처: MathWorks 문서는 매개변수만 주고 자화 식은 Nonlinear Inductor로 미룬다. 등가 회로 위치와 자화 기준은
# PC Simscape (R2026a) 측정으로 정했다 (선형 단자 어드미턴스 2.5e-15, 무부하 기록 2.1e-5 이하).
# 자화 가지는 기존 `NonlinearInductor` (310g, 권수 N₁, 기생 컨덕턴스 0)를 쓴다. Smooth 보간과 히스테리시스는 311w.

"""
    ee_magnetizing_inductor(primary_turns; parameterization=:saturation_point, inductance_H=4e-2,
        saturated_inductance_H=1e-2, saturation_flux_Wb=1.6e-4, currents_A=[0, .4, .8, 1.2, 1.6, 2],
        fluxes_Wb=[0, .161, .25, .284, .295, .299] .* 1e-3, field_strengths_A_m=[0, 200, 400, 600, 800, 1000],
        flux_densities_T=[0, .81, 1.25, 1.42, 1.48, 1.49], path_length_m=0.2, area_m2=2e-4, initial_spec=:current,
        initial_current_A=0, initial_flux_Wb=0, options...)

변압기 자화 인덕턴스 (1차 쪽, 1차 권수 기준, 기생 컨덕턴스 0)다. 기본값은 변압기 블록의 기본값이다.
"""
function ee_magnetizing_inductor(primary_turns; parameterization=:saturation_point, inductance_H=4e-2,
        saturated_inductance_H=1e-2, saturation_flux_Wb=1.6e-4, currents_A=[0, 0.4, 0.8, 1.2, 1.6, 2],
        fluxes_Wb=[0, 0.161, 0.25, 0.284, 0.295, 0.299] .* 1e-3, field_strengths_A_m=[0, 200, 400, 600, 800, 1000],
        flux_densities_T=[0, 0.81, 1.25, 1.42, 1.48, 1.49], path_length_m=0.2, area_m2=2e-4, initial_spec=:current,
        initial_current_A=0, initial_flux_Wb=0, options...)
    # options: interpolation과 히스테리시스 매개변수 (기본값은 NonlinearInductor와 같다).
    return NonlinearInductor(; parameterization=parameterization, turns=primary_turns, inductance_H=inductance_H,
        saturated_inductance_H=saturated_inductance_H, saturation_flux_Wb=saturation_flux_Wb, currents_A=currents_A,
        fluxes_Wb=fluxes_Wb, field_strengths_A_m=field_strengths_A_m, flux_densities_T=flux_densities_T,
        path_length_m=path_length_m, area_m2=area_m2, parasitic_conductance_S=0, initial_spec=initial_spec,
        initial_current_A=initial_current_A, initial_flux_Wb=initial_flux_Wb, options...)
end

# 권선 직렬 임피던스: 저항 R (바깥) + 누설 인덕턴스 L ∥ 기생 컨덕턴스 G.
struct EEWindingSeries
    resistance_Ohm::Float64
    inductance_H::Float64
    conductance_S::Float64
    initial_current_A::Float64
end

function ee_winding_series(resistance_Ohm, inductance_H, conductance_S, initial_current_A, name)
    return EEWindingSeries(ee_nonnegative_parameter(resistance_Ohm, Symbol(name, "_resistance_Ohm")),
        ee_positive_parameter(inductance_H, Symbol(name, "_leakage_inductance_H")),
        ee_nonnegative_parameter(conductance_S, Symbol(name, "_parasitic_conductance_S")),
        finite_electrical_parameter(initial_current_A, Symbol(name, "_initial_current_A")))
end

# from → (R) → 중간 → (L ∥ G) → to.
function ee_push_winding_series!(parts, name, series::EEWindingSeries, from, to)
    middle = from
    if series.resistance_Ohm > 0
        middle = "$(name)_r"
        push!(parts, ("$(name)_resistance", Resistor(; resistance_Ohm=series.resistance_Ohm), (from, middle)))
    end
    push!(parts, ("$(name)_leakage", Inductor(; inductance_H=series.inductance_H,
        parallel_conductance_S=series.conductance_S, initial_current_A=series.initial_current_A), (middle, to)))
    return parts
end

"""
    NonlinearTransformer(; primary_turns=100, secondary_turns=200, winding_parameterization=:combined,
        combined_resistance_Ohm=0.01, combined_leakage_inductance_H=1e-4, combined_parasitic_conductance_S=1e-9,
        combined_initial_current_A=0, primary_resistance_Ohm=0.01, primary_leakage_inductance_H=1e-4,
        primary_parasitic_conductance_S=1e-9, primary_initial_current_A=0, secondary_resistance_Ohm=0.01,
        secondary_leakage_inductance_H=1e-4, secondary_parasitic_conductance_S=1e-9, secondary_initial_current_A=0,
        magnetizing_resistance_Ohm=100, magnetization...)

Simscape Nonlinear Transformer다. 포트는 (1+, 1−, 2+, 2−)다. 등가 회로:

    1+ → R + (L ∥ G) → 자화 마디 m → 이상 변압기 N₁:N₂ → (2차: R₂ + (L₂ ∥ G₂)) → 2+
    자화 가지: m과 1− 사이에 R_m ∥ 자화 인덕턴스 (`NonlinearInductor`, N₁ dΦ/dt = v_m)

`winding_parameterization=:combined`이면 R_eq, L_eq, G_eq가 1차 쪽에만 있고 2차 직렬 요소는 없다. `:separate`이면
R₁, L₁, G₁ (1차)과 R₂, L₂, G₂ (2차 실제 값)다. 자화 키워드는 [`ee_magnetizing_inductor`](@ref)로 넘긴다
(`parameterization`: `:linear`, `:saturation_point`, `:flux_current`, `:bh`).
"""
struct NonlinearTransformer <: CompositeComponent
    turns_ratio::Float64
    primary::EEWindingSeries
    secondary::Union{Nothing, EEWindingSeries}
    magnetizing_resistance_Ohm::Float64
    magnetizing::NonlinearInductor
end

function NonlinearTransformer(; primary_turns=100, secondary_turns=200, winding_parameterization=:combined,
        combined_resistance_Ohm=0.01, combined_leakage_inductance_H=1e-4, combined_parasitic_conductance_S=1e-9,
        combined_initial_current_A=0, primary_resistance_Ohm=0.01, primary_leakage_inductance_H=1e-4,
        primary_parasitic_conductance_S=1e-9, primary_initial_current_A=0, secondary_resistance_Ohm=0.01,
        secondary_leakage_inductance_H=1e-4, secondary_parasitic_conductance_S=1e-9, secondary_initial_current_A=0,
        magnetizing_resistance_Ohm=100, magnetization...)
    turns1 = ee_positive_parameter(primary_turns, :primary_turns)
    turns2 = ee_positive_parameter(secondary_turns, :secondary_turns)
    if winding_parameterization === :combined
        primary = ee_winding_series(combined_resistance_Ohm, combined_leakage_inductance_H,
            combined_parasitic_conductance_S, combined_initial_current_A, :combined)
        secondary = nothing
    elseif winding_parameterization === :separate
        primary = ee_winding_series(primary_resistance_Ohm, primary_leakage_inductance_H,
            primary_parasitic_conductance_S, primary_initial_current_A, :primary)
        secondary = ee_winding_series(secondary_resistance_Ohm, secondary_leakage_inductance_H,
            secondary_parasitic_conductance_S, secondary_initial_current_A, :secondary)
    else
        throw(ArgumentError("winding_parameterization must be :combined or :separate"))
    end
    return NonlinearTransformer(turns1 / turns2, primary, secondary,
        ee_positive_parameter(magnetizing_resistance_Ohm, :magnetizing_resistance_Ohm),
        ee_magnetizing_inductor(turns1; magnetization...))
end

composite_port_domains(::NonlinearTransformer) = ntuple(_ -> Electrical, 4)

function ee_push_magnetizing!(parts, transformer)
    push!(parts, ("magnetizing_resistance", Resistor(; resistance_Ohm=transformer.magnetizing_resistance_Ohm),
        ("m", 2)))
    push!(parts, ("magnetizing_inductance", transformer.magnetizing, ("m", 2)))
    return parts
end

function composite_parts(transformer::NonlinearTransformer)
    parts = Tuple{String, Component, Tuple}[]
    ee_push_winding_series!(parts, "primary", transformer.primary, 1, "m")
    ee_push_magnetizing!(parts, transformer)
    if transformer.secondary === nothing
        push!(parts, ("ideal", IdealTransformer(; winding_ratio=transformer.turns_ratio), ("m", 2, 3, 4)))
    else
        push!(parts, ("ideal", IdealTransformer(; winding_ratio=transformer.turns_ratio), ("m", 2, "s", 4)))
        ee_push_winding_series!(parts, "secondary", transformer.secondary, "s", 3)
    end
    return parts
end

"""
    ThreeWindingNonlinearTransformer(; primary_turns=100, secondary_turns=200, tertiary_turns=200,
        primary_resistance_Ohm=0.01, primary_leakage_inductance_H=1e-4, primary_parasitic_conductance_S=1e-9,
        primary_initial_current_A=0, secondary_..., tertiary_..., magnetizing_resistance_Ohm=100, magnetization...)

Simscape Three-Winding Nonlinear Transformer다. 포트는 (1+, 1−, 2+, 2−, 3+, 3−)다. [`NonlinearTransformer`](@ref)의
분리 모드와 같고, 자화 마디에 이상 변압기 N₁:N₂, N₁:N₃가 이어지며 3차에 R₃ + (L₃ ∥ G₃)가 붙는다.
"""
struct ThreeWindingNonlinearTransformer <: CompositeComponent
    secondary_ratio::Float64
    tertiary_ratio::Float64
    primary::EEWindingSeries
    secondary::EEWindingSeries
    tertiary::EEWindingSeries
    magnetizing_resistance_Ohm::Float64
    magnetizing::NonlinearInductor
end

function ThreeWindingNonlinearTransformer(; primary_turns=100, secondary_turns=200, tertiary_turns=200,
        primary_resistance_Ohm=0.01, primary_leakage_inductance_H=1e-4, primary_parasitic_conductance_S=1e-9,
        primary_initial_current_A=0, secondary_resistance_Ohm=0.01, secondary_leakage_inductance_H=1e-4,
        secondary_parasitic_conductance_S=1e-9, secondary_initial_current_A=0, tertiary_resistance_Ohm=0.01,
        tertiary_leakage_inductance_H=1e-4, tertiary_parasitic_conductance_S=1e-9, tertiary_initial_current_A=0,
        magnetizing_resistance_Ohm=100, magnetization...)
    turns1 = ee_positive_parameter(primary_turns, :primary_turns)
    return ThreeWindingNonlinearTransformer(turns1 / ee_positive_parameter(secondary_turns, :secondary_turns),
        turns1 / ee_positive_parameter(tertiary_turns, :tertiary_turns),
        ee_winding_series(primary_resistance_Ohm, primary_leakage_inductance_H, primary_parasitic_conductance_S,
            primary_initial_current_A, :primary),
        ee_winding_series(secondary_resistance_Ohm, secondary_leakage_inductance_H, secondary_parasitic_conductance_S,
            secondary_initial_current_A, :secondary),
        ee_winding_series(tertiary_resistance_Ohm, tertiary_leakage_inductance_H, tertiary_parasitic_conductance_S,
            tertiary_initial_current_A, :tertiary),
        ee_positive_parameter(magnetizing_resistance_Ohm, :magnetizing_resistance_Ohm),
        ee_magnetizing_inductor(turns1; magnetization...))
end

composite_port_domains(::ThreeWindingNonlinearTransformer) = ntuple(_ -> Electrical, 6)

function composite_parts(transformer::ThreeWindingNonlinearTransformer)
    parts = Tuple{String, Component, Tuple}[]
    ee_push_winding_series!(parts, "primary", transformer.primary, 1, "m")
    ee_push_magnetizing!(parts, transformer)
    push!(parts, ("ideal_secondary", IdealTransformer(; winding_ratio=transformer.secondary_ratio), ("m", 2, "s", 4)))
    ee_push_winding_series!(parts, "secondary", transformer.secondary, "s", 3)
    push!(parts, ("ideal_tertiary", IdealTransformer(; winding_ratio=transformer.tertiary_ratio), ("m", 2, "t", 6)))
    ee_push_winding_series!(parts, "tertiary", transformer.tertiary, "t", 5)
    return parts
end
