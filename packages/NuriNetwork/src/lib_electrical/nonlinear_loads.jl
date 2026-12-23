# 정전류 부하, 정전력 부하, 바리스터처럼 전류가 전압의 비선형 함수인 소자를 조립한다.

"""
    ConstantCurrentLoad(; current_A=1, minimum_voltage_V=1, reverse_blocking=true, reverse_conductance_S=1e-6)

포트 순서는 (+, −)다. v = e₊ − e₋ [V]에서 + 포트로 들어가는 전류 i [A]는
v ≥ V_min이면 i = I, v < V_min이면 i = I v / V_min이다 (저항 구간).
I [A] > 0, V_min [V] > 0이고 두 식은 v = V_min에서 이어진다. Simscape처럼 v < 0이면 역방향 컨덕턴스만 남는다:
i = G_rev v (기본 1e-6 S, PC 측정 docs/problems/173 7번). `reverse_blocking=false`면 예전처럼 음의 쪽도 저항 구간이다.
"""
struct ConstantCurrentLoad <: Component
    current_A::Float64
    minimum_voltage_V::Float64
    reverse_conductance_S::Float64

    function ConstantCurrentLoad(; current_A=1, minimum_voltage_V=1, reverse_blocking=true, reverse_conductance_S=1e-6)
        current_A = positive_electrical_parameter(current_A, :current_A)
        minimum_voltage_V = positive_electrical_parameter(minimum_voltage_V, :minimum_voltage_V)
        reverse_S = reverse_blocking ? ee_nonnegative_parameter(reverse_conductance_S, :reverse_conductance_S) : NaN
        return new(current_A, minimum_voltage_V, reverse_S)
    end
end

port_domains(::ConstantCurrentLoad) = (Electrical, Electrical)
is_linear(::ConstantCurrentLoad) = false

"""
    load_current(component::ConstantCurrentLoad, voltage_V)

(i [A], di/dv [S])를 돌려준다. v ≥ V_min이면 (I, 0), 그 밖에는 (I v / V_min, I / V_min)이다.
"""
function load_current(component::ConstantCurrentLoad, voltage_V)
    if voltage_V < 0 && !isnan(component.reverse_conductance_S)
        return component.reverse_conductance_S * voltage_V, component.reverse_conductance_S
    end
    if voltage_V >= component.minimum_voltage_V
        return component.current_A, 0.0
    end
    slope_S = component.current_A / component.minimum_voltage_V
    return slope_S * voltage_V, slope_S
end

"""
    ConstantPowerLoad(; power_W=1, minimum_voltage_V=1, reverse_blocking=true, reverse_conductance_S=1e-6)

포트 순서는 (+, −)다. v = e₊ − e₋ [V]에서 + 포트로 들어가는 전류 i [A]는
v ≥ V_min이면 i = P / v, v < V_min이면 i = P v / V_min²이다 (저항 구간).
P [W] > 0, V_min [V] > 0이고 두 식은 v = V_min에서 이어진다. v < 0이면 i = G_rev v다 (`ConstantCurrentLoad`와 같음).
"""
struct ConstantPowerLoad <: Component
    power_W::Float64
    minimum_voltage_V::Float64
    reverse_conductance_S::Float64

    function ConstantPowerLoad(; power_W=1, minimum_voltage_V=1, reverse_blocking=true, reverse_conductance_S=1e-6)
        power_W = positive_electrical_parameter(power_W, :power_W)
        minimum_voltage_V = positive_electrical_parameter(minimum_voltage_V, :minimum_voltage_V)
        reverse_S = reverse_blocking ? ee_nonnegative_parameter(reverse_conductance_S, :reverse_conductance_S) : NaN
        return new(power_W, minimum_voltage_V, reverse_S)
    end
end

port_domains(::ConstantPowerLoad) = (Electrical, Electrical)
is_linear(::ConstantPowerLoad) = false

"""
    load_current(component::ConstantPowerLoad, voltage_V)

(i [A], di/dv [S])를 돌려준다. v ≥ V_min이면 (P/v, −P/v²), 그 밖에는 (P v / V_min², P / V_min²)이다.
"""
function load_current(component::ConstantPowerLoad, voltage_V)
    if voltage_V < 0 && !isnan(component.reverse_conductance_S)
        return component.reverse_conductance_S * voltage_V, component.reverse_conductance_S
    end
    if voltage_V >= component.minimum_voltage_V
        current_A = component.power_W / voltage_V
        return current_A, -current_A / voltage_V
    end
    slope_S = component.power_W / component.minimum_voltage_V^2
    return slope_S * voltage_V, slope_S
end

"""
    Varistor(; model=:piecewise_linear, clamping_voltage_V=10, off_resistance_Ohm=1e6, on_resistance_Ohm=0.1,
             reference_current_A=1e-3, reference_voltage_V=10, exponent=20)

포트 순서는 (+, −)다. 전류 i [A]는 v = e₊ − e₋ [V]의 홀함수다.

- `:piecewise_linear`: |v| ≤ V_c이면 i = v / R_off,
  그 밖에는 i = sign(v) (V_c / R_off + (|v| − V_c) / R_on)이다.
- `:power_law`: i = v / R_off + sign(v) I_ref (|v| / V_ref)^α이다 (α ≥ 1).
"""
struct Varistor <: Component
    model::Symbol
    clamping_voltage_V::Float64
    off_resistance_Ohm::Float64
    on_resistance_Ohm::Float64
    reference_current_A::Float64
    reference_voltage_V::Float64
    exponent::Float64

    function Varistor(; model=:piecewise_linear, clamping_voltage_V=10, off_resistance_Ohm=1e6, on_resistance_Ohm=0.1,
                      reference_current_A=1e-3, reference_voltage_V=10, exponent=20)
        if model !== :piecewise_linear && model !== :power_law
            throw(ArgumentError("model must be :piecewise_linear or :power_law"))
        end
        clamping_voltage_V = positive_electrical_parameter(clamping_voltage_V, :clamping_voltage_V)
        off_resistance_Ohm = positive_electrical_parameter(off_resistance_Ohm, :off_resistance_Ohm)
        on_resistance_Ohm = positive_electrical_parameter(on_resistance_Ohm, :on_resistance_Ohm)
        reference_current_A = positive_electrical_parameter(reference_current_A, :reference_current_A)
        reference_voltage_V = positive_electrical_parameter(reference_voltage_V, :reference_voltage_V)
        exponent = finite_electrical_parameter(exponent, :exponent)
        if exponent < 1
            throw(ArgumentError("exponent must be at least 1"))
        end
        return new(model, clamping_voltage_V, off_resistance_Ohm, on_resistance_Ohm,
            reference_current_A, reference_voltage_V, exponent)
    end
end

port_domains(::Varistor) = (Electrical, Electrical)
is_linear(::Varistor) = false

"""
    load_current(component::Varistor, voltage_V)

바리스터의 (i [A], di/dv [S])를 돌려준다. 식은 `Varistor`의 설명과 같다.
"""
function load_current(component::Varistor, voltage_V)
    off_conductance_S = 1 / component.off_resistance_Ohm
    magnitude_V = abs(voltage_V)
    direction = sign(voltage_V)
    if component.model === :power_law
        # 누설 저항과 거듭제곱 항을 더한다.
        ratio = magnitude_V / component.reference_voltage_V
        power_term_A = component.reference_current_A * ratio^component.exponent
        power_slope_S = component.reference_current_A * component.exponent *
            ratio^(component.exponent - 1) / component.reference_voltage_V
        return off_conductance_S * voltage_V + direction * power_term_A, off_conductance_S + power_slope_S
    end
    if magnitude_V <= component.clamping_voltage_V
        return off_conductance_S * voltage_V, off_conductance_S
    end
    # 조임 전압 위에서는 기울기 1/R_on인 직선이다.
    knee_current_A = component.clamping_voltage_V * off_conductance_S
    excess_V = magnitude_V - component.clamping_voltage_V
    on_conductance_S = 1 / component.on_resistance_Ohm
    return direction * (knee_current_A + excess_V * on_conductance_S), on_conductance_S
end

const NONLINEAR_LOADS = Union{ConstantCurrentLoad, ConstantPowerLoad, Varistor}

@inline function evaluate!(residual, jacobian, component::NONLINEAR_LOADS, view, point, mode)
    # i(v)를 v에서 1차 근사한 q = (di/dv) v + (i − (di/dv) v)로 조립한다.
    voltage_V = across_difference(point, view)
    current_A, slope_S = load_current(component, voltage_V)
    offset_A = current_A - slope_S * voltage_V
    return evaluate_dissipator!(residual, jacobian, view, point, slope_S, offset_A)
end
