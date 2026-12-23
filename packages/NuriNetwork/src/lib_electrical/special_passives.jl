# 작업 307a: Crystal, Supercapacitor, Diffusion Resistor.
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 문서에 없는 것 (가정)은 부품 docstring에 적는다.

"""
    crystal_motional_inductance_H(; parameterization=:series, series_frequency_Hz=32.764e3,
        parallel_frequency_Hz=32.768e3, motional_capacitance_F=0.0035e-12, load_capacitance_F=12.5e-12,
        shunt_capacitance_F=1.6e-12, motional_inductance_H=6742)

Crystal의 운동 인덕턴스 L₁ [H]이다.

    :series     L₁ = 1/((2π f_s)² C₁)
    :parallel   L₁ = (C₁ + C₀ + C_L)/((2π f_a)² C₁ (C₀ + C_L))
    :equivalent_circuit   L₁ (그대로)
"""
function crystal_motional_inductance_H(; parameterization=:series, series_frequency_Hz=32.764e3,
        parallel_frequency_Hz=32.768e3, motional_capacitance_F=0.0035e-12, load_capacitance_F=12.5e-12,
        shunt_capacitance_F=1.6e-12, motional_inductance_H=6742)
    motional_C = motional_capacitance_F
    if parameterization == :series
        return 1 / ((2pi * series_frequency_Hz)^2 * motional_C)
    elseif parameterization == :parallel
        outer_C = shunt_capacitance_F + load_capacitance_F
        return (motional_C + outer_C) / ((2pi * parallel_frequency_Hz)^2 * motional_C * outer_C)
    end
    return motional_inductance_H
end

"""
    Crystal(; parameterization=:series, series_frequency_Hz=32.764e3, parallel_frequency_Hz=32.768e3,
            motional_inductance_H=6742, resistance_parameterization=:resistance, quality_factor=90000,
            series_resistance_Ohm=15e3, motional_capacitance_F=0.0035e-12, load_capacitance_F=12.5e-12,
            shunt_capacitance_F=1.6e-12, initial_voltage_V=0)

Crystal 합성 부품이다. 포트 (+, −). C₀가 (R₁, L₁, C₁ 직렬 가지)와 나란하다. L₁은
`crystal_motional_inductance_H`, R₁은 그대로 또는 Q로 R₁ = 2π f L₁/Q (f = 고른 공진 주파수 f_s 또는 f_a)다.

    C₀ dv₀/dt = i₀,   L₁ di₁/dt = v − R₁ i₁ − v₁,   C₁ dv₁/dt = i₁

하위 부품은 "shunt" (C₀, Foundation `Capacitor`, 직렬 저항 1e-6 Ω), "resistance" (R₁), "inductance" (L₁),
"motional" (C₁)이고 안쪽 마디는 "m1", "m2"다. 처음 전압 v₀ = v₁ = initial_voltage_V, i₁ = 0 (출력 전류 0).
가정: Q 방식의 f는 매개변수화에서 고른 공진 주파수다. 등가 회로 방식에서 Q를 쓰면 f = 1/(2π√(L₁C₁))다.
"""
struct Crystal <: CompositeComponent
    resistance_Ohm::Float64
    inductance_H::Float64
    motional_capacitance_F::Float64
    shunt_capacitance_F::Float64
    initial_voltage_V::Float64

    function Crystal(; parameterization=:series, series_frequency_Hz=32.764e3, parallel_frequency_Hz=32.768e3,
            motional_inductance_H=6742, resistance_parameterization=:resistance, quality_factor=90000,
            series_resistance_Ohm=15e3, motional_capacitance_F=0.0035e-12, load_capacitance_F=12.5e-12,
            shunt_capacitance_F=1.6e-12, initial_voltage_V=0)
        if parameterization ∉ (:series, :parallel, :equivalent_circuit)
            throw(ArgumentError("parameterization must be :series, :parallel or :equivalent_circuit"))
        end
        if resistance_parameterization != :resistance && resistance_parameterization != :quality_factor
            throw(ArgumentError("resistance_parameterization must be :resistance or :quality_factor"))
        end
        motional_C = positive_electrical_parameter(motional_capacitance_F, :motional_capacitance_F)
        shunt_C = positive_electrical_parameter(shunt_capacitance_F, :shunt_capacitance_F)
        inductance = positive_electrical_parameter(crystal_motional_inductance_H(; parameterization=parameterization,
            series_frequency_Hz=positive_electrical_parameter(series_frequency_Hz, :series_frequency_Hz),
            parallel_frequency_Hz=positive_electrical_parameter(parallel_frequency_Hz, :parallel_frequency_Hz),
            motional_capacitance_F=motional_C,
            load_capacitance_F=ee_nonnegative_parameter(load_capacitance_F, :load_capacitance_F),
            shunt_capacitance_F=shunt_C, motional_inductance_H=motional_inductance_H), :motional_inductance_H)
        if resistance_parameterization == :quality_factor
            if parameterization == :series
                frequency_Hz = series_frequency_Hz
            elseif parameterization == :parallel
                frequency_Hz = parallel_frequency_Hz
            else
                frequency_Hz = 1 / (2pi * sqrt(inductance * motional_C))
            end
            resistance = 2pi * frequency_Hz * inductance / positive_electrical_parameter(quality_factor, :quality_factor)
        else
            resistance = positive_electrical_parameter(series_resistance_Ohm, :series_resistance_Ohm)
        end
        return new(resistance, inductance, motional_C, shunt_C,
            finite_electrical_parameter(initial_voltage_V, :initial_voltage_V))
    end
end

composite_port_domains(::Crystal) = (Electrical, Electrical)

function composite_parts(composite::Crystal)
    parts = Tuple{String, Component, Tuple}[]
    push!(parts, ("shunt", Capacitor(; capacitance_F=composite.shunt_capacitance_F,
        initial_voltage_V=composite.initial_voltage_V), (1, 2)))
    push!(parts, ("resistance", Resistor(; resistance_Ohm=composite.resistance_Ohm), (1, "m1")))
    push!(parts, ("inductance", Inductor(; inductance_H=composite.inductance_H, parallel_conductance_S=0),
        ("m1", "m2")))
    push!(parts, ("motional", Capacitor(; capacitance_F=composite.motional_capacitance_F, series_resistance_Ohm=0,
        initial_voltage_V=composite.initial_voltage_V), ("m2", 2)))
    return parts
end

"""
    Supercapacitor(; resistances_Ohm=[0.2, 90, 1000], capacitances_F=[2.5, 1.5, 4.0], voltage_gain_F_V=0.95,
                   self_discharge_resistance_Ohm=Inf, series_cells=1, parallel_cells=1, initial_voltage_V=0,
                   discharge_across_string=true)

Supercapacitor다. 포트 (+, −). 셀 하나는 RC 가지 셋 (R_n, C_n)과 자가 방전 저항 R_d가 나란하다. 상태는 가지
축전기 전압 V_cn이다. v는 블록 전압, N_s, N_p는 직렬·병렬 셀 수다.

    i_n = (v/N_s − V_cn)/R_n
    i₁ = (C₁ + K_v V_c1) dV_c1/dt (V_c1 > 0),   i₁ = C₁ dV_c1/dt (그 밖)
    i_n = C_n dV_cn/dt (n = 2, 3)
    i = N_p (i₁ + i₂ + i₃ + v/R_d)

자가 방전 저항 R_d는 Simscape처럼 직렬 셀 줄 전체의 양단에 하나다 (PC 측정 docs/problems/173 8번).
`discharge_across_string=false`면 예전처럼 셀마다 하나 (전류 N_p (v/N_s)/R_d)다. 처음 V_cn = initial_voltage_V/N_s.
"""
struct Supercapacitor <: Component
    resistances_Ohm::NTuple{3, Float64}
    capacitances_F::NTuple{3, Float64}
    voltage_gain_F_V::Float64
    discharge_conductance_S::Float64
    series_cells::Float64
    parallel_cells::Float64
    initial_voltage_V::Float64

    function Supercapacitor(; resistances_Ohm=[0.2, 90, 1000], capacitances_F=[2.5, 1.5, 4.0], voltage_gain_F_V=0.95,
            self_discharge_resistance_Ohm=Inf, series_cells=1, parallel_cells=1, initial_voltage_V=0,
            discharge_across_string=true)
        if length(resistances_Ohm) != 3 || length(capacitances_F) != 3
            throw(ArgumentError("resistances_Ohm and capacitances_F need three values"))
        end
        resistances = (positive_electrical_parameter(resistances_Ohm[1], :resistances_Ohm),
            positive_electrical_parameter(resistances_Ohm[2], :resistances_Ohm),
            positive_electrical_parameter(resistances_Ohm[3], :resistances_Ohm))
        capacitances = (positive_electrical_parameter(capacitances_F[1], :capacitances_F),
            positive_electrical_parameter(capacitances_F[2], :capacitances_F),
            positive_electrical_parameter(capacitances_F[3], :capacitances_F))
        # Inf (기본값)는 자가 방전 없음이다.
        discharge_S = 0.0
        if !isinf(self_discharge_resistance_Ohm)
            discharge_S = 1 / positive_electrical_parameter(self_discharge_resistance_Ohm,
                :self_discharge_resistance_Ohm)
        end
        # 셀 전압 기준 컨덕턴스로 바꿔 둔다: 줄 양단이면 셀 전압으로 본 값은 N_s G_d다.
        if discharge_across_string
            discharge_S *= positive_electrical_parameter(series_cells, :series_cells)
        end
        return new(resistances, capacitances, ee_nonnegative_parameter(voltage_gain_F_V, :voltage_gain_F_V),
            discharge_S, positive_electrical_parameter(series_cells, :series_cells),
            positive_electrical_parameter(parallel_cells, :parallel_cells),
            finite_electrical_parameter(initial_voltage_V, :initial_voltage_V))
    end
end

port_domains(::Supercapacitor) = (Electrical, Electrical)
component_states(::Supercapacitor) = 3
initial_states(component::Supercapacitor) = fill(component.initial_voltage_V / component.series_cells, 3)

@inline function evaluate!(residual, jacobian, component::Supercapacitor, view, point, mode)
    # + 포트로 들어가는 전류 i = G v + i₀: G = N_p (Σ 1/R_n + G_d)/N_s, i₀ = −N_p Σ V_cn/R_n.
    # G_d는 셀 전압 기준 값이다 (줄 양단 저항이면 생성자에서 N_s를 곱해 둠).
    conductance_S = component.discharge_conductance_S
    offset_A = 0.0
    for n in 1:3
        conductance_S += 1 / component.resistances_Ohm[n]
        offset_A -= state(point, view, n) / component.resistances_Ohm[n]
    end
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.parallel_cells * conductance_S /
        component.series_cells, component.parallel_cells * offset_A)
    return nothing
end

@inline function state_derivatives!(dx, component::Supercapacitor, view, point, mode)
    cell_V = across_difference(point, view) / component.series_cells
    for n in 1:3
        branch_V = state(point, view, n)
        current_A = (cell_V - branch_V) / component.resistances_Ohm[n]
        capacitance_F = component.capacitances_F[n]
        if n == 1 && branch_V > 0
            capacitance_F += component.voltage_gain_F_V * branch_V
        end
        dx[view.states[n]] = current_A / capacitance_F
    end
    return nothing
end

"""
    diffusion_resistance_Ohm(component, voltage_V)

Diffusion Resistor의 저항 [Ω]이다 (v_pn = 포트 전압).

    R = R₀ (1 − p₂ − p₃ + p₂ √(1 + (θ₂ v_pn)²) + p₃ ∛(1 + |θ₃ v_pn|³))
"""
function diffusion_resistance_Ohm(component, voltage_V)
    quadratic = sqrt(1 + (component.quadratic_inverse_V * voltage_V)^2)
    linear = cbrt(1 + abs(component.linear_inverse_V * voltage_V)^3)
    return component.resistance_Ohm * (1 - component.quadratic_coefficient - component.linear_coefficient +
        component.quadratic_coefficient * quadratic + component.linear_coefficient * linear)
end

"""
    DiffusionResistor(; resistance_Ohm=1, tolerance_percent=5, tolerance_application=:none, parameterization=:simplified,
                      critical_voltage_V=4, corner_voltage_V=2, quadratic_coefficient=0.25, quadratic_inverse_V=0.25,
                      linear_coefficient=0.25, linear_inverse_V=0.25)

Diffusion Resistor다. 포트 (+, −). i = v/R(v), R은 `diffusion_resistance_Ohm`이다. :simplified이면
p₂ = p₃ = v_co/(2 v_crit), θ₂ = θ₃ = 1/v_co다 (v_co < v_crit, Simscape 기록으로 확인, docs/problems/173 9번). 공차 적용 :max이면 R₀ (1 + tol),
:min이면 R₀ (1 − tol), :none이면 R₀다.

빠진 선택지: 열 포트 (온도 계수, 열 질량), 무작위 공차, 동작 한계, 고장, 열 잡음.
"""
struct DiffusionResistor <: Component
    resistance_Ohm::Float64
    quadratic_coefficient::Float64
    quadratic_inverse_V::Float64
    linear_coefficient::Float64
    linear_inverse_V::Float64

    function DiffusionResistor(; resistance_Ohm=1, tolerance_percent=5, tolerance_application=:none,
            parameterization=:simplified, critical_voltage_V=4, corner_voltage_V=2, quadratic_coefficient=0.25,
            quadratic_inverse_V=0.25, linear_coefficient=0.25, linear_inverse_V=0.25)
        nominal = positive_electrical_parameter(resistance_Ohm, :resistance_Ohm)
        tolerance = ee_nonnegative_parameter(tolerance_percent, :tolerance_percent) / 100
        if tolerance_application == :max
            nominal *= 1 + tolerance
        elseif tolerance_application == :min
            nominal *= 1 - tolerance
        elseif tolerance_application != :none
            throw(ArgumentError("tolerance_application must be :none, :max or :min"))
        end
        if parameterization == :simplified
            critical_V = positive_electrical_parameter(critical_voltage_V, :critical_voltage_V)
            corner_V = positive_electrical_parameter(corner_voltage_V, :corner_voltage_V)
            if corner_V >= critical_V
                throw(ArgumentError("corner_voltage_V must be less than critical_voltage_V"))
            end
            coefficient = corner_V / (2 * critical_V)
            inverse_V = 1 / corner_V
            return new(nominal, coefficient, inverse_V, coefficient, inverse_V)
        elseif parameterization != :coefficients
            throw(ArgumentError("parameterization must be :simplified or :coefficients"))
        end
        return new(nominal, ee_nonnegative_parameter(quadratic_coefficient, :quadratic_coefficient),
            ee_nonnegative_parameter(quadratic_inverse_V, :quadratic_inverse_V),
            ee_nonnegative_parameter(linear_coefficient, :linear_coefficient),
            ee_nonnegative_parameter(linear_inverse_V, :linear_inverse_V))
    end
end

port_domains(::DiffusionResistor) = (Electrical, Electrical)
is_linear(::DiffusionResistor) = false

@inline function evaluate!(residual, jacobian, component::DiffusionResistor, view, point, mode)
    voltage_V = across_difference(point, view)
    resistance = diffusion_resistance_Ohm(component, voltage_V)
    # dR/dv = R₀ (p₂ θ₂² v/√(1 + (θ₂ v)²) + p₃ θ₃³ v |v| /(1 + |θ₃ v|³)^(2/3)).
    quadratic_root = sqrt(1 + (component.quadratic_inverse_V * voltage_V)^2)
    linear_root = cbrt(1 + abs(component.linear_inverse_V * voltage_V)^3)
    slope = component.resistance_Ohm * (component.quadratic_coefficient * component.quadratic_inverse_V^2 *
        voltage_V / quadratic_root + component.linear_coefficient * component.linear_inverse_V^3 * voltage_V *
        abs(voltage_V) / linear_root^2)
    current_A = voltage_V / resistance
    conductance_S = 1 / resistance - voltage_V * slope / resistance^2
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_conductance!(jacobian, view, 1, 2, conductance_S)
    return nothing
end
