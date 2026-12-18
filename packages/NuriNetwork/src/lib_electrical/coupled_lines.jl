# 작업 309b: Coupled Lines (Pair), Coupled Lines (Three-Phase).
#
# 식 출처는 MathWorks 문서다: V = R I + L dI/dt, I_total = I + diag(G) V, L_m = k √(L_i L_j).

# 대칭 양의 정부호 행렬 (열 우선 벡터, 크기 n)의 역행렬. 양의 정부호가 아니면 오류 (수동 소자 조건).
function ee_symmetric_inverse(matrix::Vector{Float64}, n)
    # Cholesky 분해 A = C Cᵀ로 양의 정부호를 확인한다.
    lower = zeros(n, n)
    for j in 1:n
        diagonal = matrix[(j - 1) * n + j]
        for k in 1:(j - 1)
            diagonal -= lower[j, k]^2
        end
        if diagonal <= 0
            throw(ArgumentError("inductance matrix must be positive definite (passive device)"))
        end
        lower[j, j] = sqrt(diagonal)
        for i in (j + 1):n
            value = matrix[(j - 1) * n + i]
            for k in 1:(j - 1)
                value -= lower[i, k] * lower[j, k]
            end
            lower[i, j] = value / lower[j, j]
        end
    end
    # A⁻¹의 열 e_j를 앞·뒤 대입으로 푼다.
    inverse = zeros(n * n)
    for j in 1:n
        y = zeros(n)
        for i in 1:n
            value = i == j ? 1.0 : 0.0
            for k in 1:(i - 1)
                value -= lower[i, k] * y[k]
            end
            y[i] = value / lower[i, i]
        end
        x = zeros(n)
        for i in n:-1:1
            value = y[i]
            for k in (i + 1):n
                value -= lower[k, i] * x[k]
            end
            x[i] = value / lower[i, i]
        end
        for i in 1:n
            inverse[(j - 1) * n + i] = x[i]
        end
    end
    return inverse
end

"""
    CoupledLines

결합 선로 n개 (`CoupledLinesPair`, `CoupledLinesThreePhase`로 만든다). 선로 k의 단자 전압 V_k (양 − 음 포트),
상태는 선로 전류 I_k (양 포트로 들어감)다.

    V = R I + L dI/dt,   I_total = I + diag(G) V

R, L은 대칭 행렬 (열 우선 저장), L은 양의 정부호다.
"""
struct CoupledLines <: Component
    lines::Int
    three_phase_layout::Bool
    resistance_Ohm::Vector{Float64}
    inverse_inductance_1_H::Vector{Float64}
    conductance_S::Vector{Float64}
end

# 선로 k의 (양, 음) 포트. 쌍: (1+, 1−, 2+, 2−), 3상: (a1, b1, c1, a2, b2, c2).
@inline function ee_coupled_line_ports(component::CoupledLines, k)
    if component.three_phase_layout
        return k, k + component.lines
    end
    return 2k - 1, 2k
end

function ee_coupled_lines(lines, three_phase_layout, self_inductances, mutual_inductances, self_resistances,
        mutual_resistances, conductances)
    inductance = zeros(lines * lines)
    resistance = zeros(lines * lines)
    pair = 0
    for i in 1:lines
        inductance[(i - 1) * lines + i] = positive_electrical_parameter(self_inductances[i], :line_inductance_H)
        resistance[(i - 1) * lines + i] = ee_nonnegative_parameter(self_resistances[i], :line_resistance_Ohm)
        for j in (i + 1):lines
            pair += 1
            mutual_L = finite_electrical_parameter(mutual_inductances[pair], :mutual_inductance_H)
            mutual_R = ee_nonnegative_parameter(mutual_resistances[pair], :mutual_resistance_Ohm)
            inductance[(j - 1) * lines + i] = mutual_L
            inductance[(i - 1) * lines + j] = mutual_L
            resistance[(j - 1) * lines + i] = mutual_R
            resistance[(i - 1) * lines + j] = mutual_R
        end
    end
    return CoupledLines(lines, three_phase_layout, resistance, ee_symmetric_inverse(inductance, lines),
        [ee_nonnegative_parameter(value, :leakage_conductance_S) for value in conductances])
end

"""
    CoupledLinesPair(; parameterization=:balanced, line_inductance_H=1e-3, line_inductances_H=(1e-3, 1e-3),
        mutual_inductance_H=3e-4, line_resistance_Ohm=0.001, line_resistances_Ohm=(0.001, 0.001),
        mutual_resistance_Ohm=0, leakage_conductance_S=1e-9, leakage_conductances_S=(1e-9, 1e-9))

Coupled Lines (Pair)다. 포트 (1+, 1−, 2+, 2−). :balanced이면 두 선로가 같은 L, R, G를 쓰고, :general이면 선로마다
값을 준다. 식은 `CoupledLines`다 (L_m은 상호 인덕턴스, R_m은 상호 저항).
"""
function CoupledLinesPair(; parameterization=:balanced, line_inductance_H=1e-3, line_inductances_H=(1e-3, 1e-3),
        mutual_inductance_H=3e-4, line_resistance_Ohm=0.001, line_resistances_Ohm=(0.001, 0.001),
        mutual_resistance_Ohm=0, leakage_conductance_S=1e-9, leakage_conductances_S=(1e-9, 1e-9))
    if parameterization == :balanced
        inductances = (line_inductance_H, line_inductance_H)
        resistances = (line_resistance_Ohm, line_resistance_Ohm)
        conductances = (leakage_conductance_S, leakage_conductance_S)
    elseif parameterization == :general
        inductances = line_inductances_H
        resistances = line_resistances_Ohm
        conductances = leakage_conductances_S
        if length(inductances) != 2 || length(resistances) != 2 || length(conductances) != 2
            throw(ArgumentError("general parameters need two values"))
        end
    else
        throw(ArgumentError("parameterization must be :balanced or :general"))
    end
    return ee_coupled_lines(2, false, inductances, (mutual_inductance_H,), resistances, (mutual_resistance_Ohm,),
        conductances)
end

"""
    CoupledLinesThreePhase(; parameterization=:balanced, line_inductance_H=1e-3, line_inductances_H=(1e-3, 1e-3, 1e-3),
        mutual_inductance_H=3e-4, mutual_inductances_H=(3e-4, 3e-4, 3e-4), line_resistance_Ohm=0.001,
        line_resistances_Ohm=(0.001, 0.001, 0.001), mutual_resistance_Ohm=0, mutual_resistances_Ohm=(0, 0, 0),
        leakage_conductance_S=1e-9, leakage_conductances_S=(1e-9, 1e-9, 1e-9))

Coupled Lines (Three-Phase)다. 포트 (a1, b1, c1, a2, b2, c2) (Expanded three-phase ports, 선로 a는 a1 → a2).
:general의 상호 값 순서는 (ab, ac, bc)다. 식은 `CoupledLines`다. 고장 (Faults) 선택지는 없다.
"""
function CoupledLinesThreePhase(; parameterization=:balanced, line_inductance_H=1e-3,
        line_inductances_H=(1e-3, 1e-3, 1e-3), mutual_inductance_H=3e-4, mutual_inductances_H=(3e-4, 3e-4, 3e-4),
        line_resistance_Ohm=0.001, line_resistances_Ohm=(0.001, 0.001, 0.001), mutual_resistance_Ohm=0,
        mutual_resistances_Ohm=(0, 0, 0), leakage_conductance_S=1e-9, leakage_conductances_S=(1e-9, 1e-9, 1e-9))
    if parameterization == :balanced
        inductances = ntuple(_ -> line_inductance_H, 3)
        mutual_L = ntuple(_ -> mutual_inductance_H, 3)
        resistances = ntuple(_ -> line_resistance_Ohm, 3)
        mutual_R = ntuple(_ -> mutual_resistance_Ohm, 3)
        conductances = ntuple(_ -> leakage_conductance_S, 3)
    elseif parameterization == :general
        inductances = line_inductances_H
        mutual_L = mutual_inductances_H
        resistances = line_resistances_Ohm
        mutual_R = mutual_resistances_Ohm
        conductances = leakage_conductances_S
        for values in (inductances, mutual_L, resistances, mutual_R, conductances)
            if length(values) != 3
                throw(ArgumentError("general parameters need three values"))
            end
        end
    else
        throw(ArgumentError("parameterization must be :balanced or :general"))
    end
    return ee_coupled_lines(3, true, inductances, mutual_L, resistances, mutual_R, conductances)
end

port_domains(component::CoupledLines) = ntuple(_ -> Electrical, 2 * component.lines)
component_states(component::CoupledLines) = component.lines
initial_states(component::CoupledLines) = zeros(component.lines)

@inline function evaluate!(residual, jacobian, component::CoupledLines, view, point, mode)
    for k in 1:component.lines
        positive, negative = ee_coupled_line_ports(component, k)
        # 단자 전류 = I_k (상태) + G_k V_k.
        ee_stamp_branch!(residual, jacobian, view, point, positive, negative, component.conductance_S[k],
            state(point, view, k))
    end
    return nothing
end

@inline function state_derivatives!(dx, component::CoupledLines, view, point, mode)
    n = component.lines
    # dI/dt = L⁻¹ (V − R I).
    for row in 1:n
        rate = 0.0
        for column in 1:n
            positive, negative = ee_coupled_line_ports(component, column)
            drop_V = across(point, view, positive) - across(point, view, negative)
            for k in 1:n
                drop_V -= component.resistance_Ohm[(k - 1) * n + column] * state(point, view, k)
            end
            rate += component.inverse_inductance_1_H[(column - 1) * n + row] * drop_V
        end
        dx[view.states[row]] = rate
    end
    return nothing
end
