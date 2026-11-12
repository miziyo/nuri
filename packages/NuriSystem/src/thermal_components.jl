# 온도는 across 변수, 열유량은 through 변수다.
# 부품의 식을 분리해 두면 연결 방향과 무관하게 절점 보존식을 조립할 수 있다.

"""
    ThermalComponent

열 부품의 추상 타입이다. 절점에서는 유입 열유량의 합이 온도 변화에 쓰인다.
온도는 [K], 열유량은 [W]를 사용한다.

    C dT/dt = ΣQ
"""
abstract type ThermalComponent end

"""
    ThermalResistor(R)

두 절점 사이의 열저항이다. `R` [K/W]는 유한한 양수여야 한다.

    Q_ab = (T_a - T_b)/R

조건을 어기면 `ArgumentError`를 던진다.
"""
struct ThermalResistor <: ThermalComponent
    resistance_K_W::Float64
    function ThermalResistor(resistance_K_W::Real)
        resistance_K_W = Float64(resistance_K_W)
        if !isfinite(resistance_K_W) || resistance_K_W <= 0
            throw(ArgumentError("R [K/W] must be positive and finite"))
        end
        return new(resistance_K_W)
    end
end

"""
    ThermalCapacitor(C, T0)

유입 열유량을 저장하는 열용량이다.

    C dT/dt = ΣQ

# 인자
- `C`: 유한한 양수 열용량 [J/K].
- `T0`: 유한한 초기 온도 [K].

조건을 어기면 `ArgumentError`를 던진다.
"""
struct ThermalCapacitor <: ThermalComponent
    capacity_J_K::Float64
    initial_temperature_K::Float64
    function ThermalCapacitor(capacity_J_K::Real, T0::Real)
        capacity_J_K = Float64(capacity_J_K)
        initial_temperature_K = Float64(T0)
        if !isfinite(capacity_J_K) || capacity_J_K <= 0
            throw(ArgumentError("C [J/K] must be positive and finite"))
        end
        if !isfinite(initial_temperature_K)
            throw(ArgumentError("T0 [K] must be finite"))
        end
        return new(capacity_J_K, initial_temperature_K)
    end
end

"""
    HeatSource(Q)

절점에 일정한 `Q` [W]를 공급한다. 양수는 절점으로의 유입이다.

    C dT/dt = ΣQ

`Q`가 유한하지 않으면 `ArgumentError`를 던진다.
"""
struct HeatSource <: ThermalComponent
    heat_flow_W::Float64
    function HeatSource(heat_flow_W::Real)
        heat_flow_W = Float64(heat_flow_W)
        if !isfinite(heat_flow_W)
            throw(ArgumentError("Q [W] must be finite"))
        end
        return new(heat_flow_W)
    end
end

"""
    ControlledHeatSource()

입력 포트의 열유량 [W]를 절점에 공급한다.

    Q = u
    C dT/dt = ΣQ
"""
struct ControlledHeatSource <: ThermalComponent end

"""
    FixedTemperature(T)

절점 온도를 지정한 `T` [K]로 고정한다.

    T_node = T

`T`가 유한하지 않으면 `ArgumentError`를 던진다.
"""
struct FixedTemperature <: ThermalComponent
    temperature_K::Float64
    function FixedTemperature(T::Real)
        temperature_K = Float64(T)
        if !isfinite(temperature_K)
            throw(ArgumentError("T [K] must be finite"))
        end
        return new(temperature_K)
    end
end

"""
    ControlledTemperature()

절점 온도를 입력 포트의 온도 [K]로 고정한다.

    T_node = u
"""
struct ControlledTemperature <: ThermalComponent end
