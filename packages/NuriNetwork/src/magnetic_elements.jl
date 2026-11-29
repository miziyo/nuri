# 자기 회로의 릴럭턴스, 영구 자석, 전기-자기 변환 방정식을 조립한다.

function finite_magnetic_parameter(value, label)
    if !isa(value, Real)
        throw(ArgumentError("$label must be a finite number"))
    end
    parameter = Float64(value)
    if !isfinite(parameter)
        throw(ArgumentError("$label must be finite"))
    end
    return parameter
end

function positive_magnetic_parameter(value, label)
    parameter = finite_magnetic_parameter(value, label)
    if parameter <= 0
        throw(ArgumentError("$label must be positive"))
    end
    return parameter
end

"""
    FundamentalReluctance(; reluctance_1_H=8e4)

포트 N에서 S로 흐르는 자속 φ [Wb]와 기자력 차 Δmmf [A]는 Δmmf = R φ를 만족한다.
R [1/H]이 0이면 Δmmf = 0을 두고 내부 미지수로 자속을 구한다.
"""
struct FundamentalReluctance <: Component
    reluctance_1_H::Float64

    function FundamentalReluctance(; reluctance_1_H=8e4)
        reluctance_1_H = finite_magnetic_parameter(reluctance_1_H, "reluctance_1_H (R) [1/H]")
        if reluctance_1_H < 0
            throw(ArgumentError("reluctance_1_H (R) [1/H] must be nonnegative"))
        end
        return new(reluctance_1_H)
    end
end

port_domains(::FundamentalReluctance) = (Magnetic, Magnetic)
component_internals(component::FundamentalReluctance) = Int(iszero(component.reluctance_1_H))

@inline function evaluate!(residual, jacobian, component::FundamentalReluctance, view, point, mode)
    if iszero(component.reluctance_1_H)
        return evaluate_across_source!(residual, jacobian, view, point, 0.0)
    end
    return evaluate_dissipator!(residual, jacobian, view, point, inv(component.reluctance_1_H))
end

"""
    Reluctance(; gap_length_m=1e-3, area_m2=0.01, relative_permeability=1)

포트 N에서 S로 흐르는 자속 φ [Wb]는 φ = Δmmf/R이다. Δmmf [A]는 N과 S 사이의
기자력 차이고 R = g/(μ₀ μᵣ A) [1/H]이다. 간격 g는 [m], 단면적 A는 [m²],
상대 투자율 μᵣ은 무차원이다. 케이스 파일에서도 g는 [m]로 입력한다.
"""
struct Reluctance <: Component
    reluctance_1_H::Float64

    function Reluctance(; gap_length_m=1e-3, area_m2=0.01, relative_permeability=1)
        gap_length_m = positive_magnetic_parameter(gap_length_m, "gap_length_m (g) [m]")
        area_m2 = positive_magnetic_parameter(area_m2, "area_m2 (CSA) [m²]")
        relative_permeability = positive_magnetic_parameter(relative_permeability,
            "relative_permeability (mur) [dimensionless]")
        reluctance_1_H = gap_length_m / (MAGNETIC_CONSTANT_WB_M_A * relative_permeability * area_m2)
        return new(reluctance_1_H)
    end
end

port_domains(::Reluctance) = (Magnetic, Magnetic)

@inline function evaluate!(residual, jacobian, component::Reluctance, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, inv(component.reluctance_1_H))
end

"""
    PermanentMagnet(; area_m2=2.5e-5, length_m=0.02, parameterization=:br_and_mu,
        relative_permeability=1.05, remanent_flux_density_T=1.2,
        coercivity_A_m=1.2 / 1.05 / MAGNETIC_CONSTANT_WB_M_A)

포트 N에서 S로 흐르는 자속은 φ = a (B₀ + μ Δmmf/l) [Wb]다. 기자력 차 Δmmf는 [A],
단면적 a는 [m²], 길이 l은 [m], 잔류 자속 밀도 bᵣ은 [T], 보자력 h꜀는 [A/m],
상대 투자율 μᵣ은 무차원이다. 케이스 파일에서도 a는 [m²]로 입력한다.
`:br_and_mu`는 B₀ = bᵣ, μ = μᵣ μ₀, `:br_and_hc`는 B₀ = bᵣ, μ = bᵣ/h꜀,
`:mu_and_hc`는 μ = μᵣ μ₀, B₀ = μ h꜀를 쓴다.
"""
struct PermanentMagnet <: Component
    offset_flux_Wb::Float64
    permeance_H::Float64

    function PermanentMagnet(; area_m2=2.5e-5, length_m=0.02, parameterization=:br_and_mu,
            relative_permeability=1.05, remanent_flux_density_T=1.2,
            coercivity_A_m=1.2 / 1.05 / MAGNETIC_CONSTANT_WB_M_A)
        area_m2 = positive_magnetic_parameter(area_m2, "area_m2 (a) [m²]")
        length_m = positive_magnetic_parameter(length_m, "length_m (l) [m]")
        relative_permeability = positive_magnetic_parameter(relative_permeability,
            "relative_permeability (muR) [dimensionless]")
        remanent_flux_density_T = positive_magnetic_parameter(remanent_flux_density_T,
            "remanent_flux_density_T (bR) [T]")
        coercivity_A_m = positive_magnetic_parameter(coercivity_A_m, "coercivity_A_m (hC) [A/m]")

        # 매개변수화에 따라 자속 밀도 절편 B₀와 투자율 μ를 정한다.
        if parameterization === :br_and_mu
            permeability_Wb_m_A = relative_permeability * MAGNETIC_CONSTANT_WB_M_A
            offset_density_T = remanent_flux_density_T
        elseif parameterization === :br_and_hc
            permeability_Wb_m_A = remanent_flux_density_T / coercivity_A_m
            offset_density_T = remanent_flux_density_T
        elseif parameterization === :mu_and_hc
            permeability_Wb_m_A = relative_permeability * MAGNETIC_CONSTANT_WB_M_A
            offset_density_T = permeability_Wb_m_A * coercivity_A_m
        else
            throw(ArgumentError("parameterization must be :br_and_mu, :br_and_hc, or :mu_and_hc"))
        end
        offset_flux_Wb = area_m2 * offset_density_T
        permeance_H = area_m2 * permeability_Wb_m_A / length_m
        return new(offset_flux_Wb, permeance_H)
    end
end

port_domains(::PermanentMagnet) = (Magnetic, Magnetic)

@inline function evaluate!(residual, jacobian, component::PermanentMagnet, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, component.permeance_H, component.offset_flux_Wb)
end

"""
    VariableReluctance(; minimum_length_m=0, area_m2=0.01, relative_permeability=1)

포트 N과 S의 기자력 차는 Δmmf = R φ [A]다. R = max(X, X_min)/(μ₀ μᵣ A) [1/H]로,
입력 X와 최소 길이 X_min은 [m], 단면적 A는 [m²], 상대 투자율 μᵣ은 무차원이다.
N에서 S로 흐르는 자속 φ [Wb]는 R이 0일 때도 내부 미지수로 구한다.
"""
struct VariableReluctance <: Component
    minimum_length_m::Float64
    permeability_area_Wb_m_A::Float64

    function VariableReluctance(; minimum_length_m=0, area_m2=0.01, relative_permeability=1)
        minimum_length_m = finite_magnetic_parameter(minimum_length_m, "minimum_length_m (Xmin) [m]")
        if minimum_length_m < 0
            throw(ArgumentError("minimum_length_m (Xmin) [m] must be nonnegative"))
        end
        area_m2 = positive_magnetic_parameter(area_m2, "area_m2 (CSA) [m²]")
        relative_permeability = positive_magnetic_parameter(relative_permeability,
            "relative_permeability (mur) [dimensionless]")
        permeability_area_Wb_m_A = MAGNETIC_CONSTANT_WB_M_A * relative_permeability * area_m2
        return new(minimum_length_m, permeability_area_Wb_m_A)
    end
end

port_domains(::VariableReluctance) = (Magnetic, Magnetic)
component_internals(::VariableReluctance) = 1
component_inputs(::VariableReluctance) = 1
is_linear(::VariableReluctance) = false

@inline function evaluate!(residual, jacobian, component::VariableReluctance, view, point, mode)
    # 입력 길이를 제한한 뒤 잔차 Δmmf − R φ와 그 편미분을 더한다.
    gap_length_m = max(input(point, view, 1), component.minimum_length_m)
    reluctance_1_H = gap_length_m / component.permeability_area_Wb_m_A
    flux_Wb = internal(point, view, 1)
    evaluate_through_source!(residual, view, flux_Wb)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, across_difference(point, view) - reluctance_1_H * flux_Wb)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -reluctance_1_H)
    return nothing
end

"""
    ElectromagneticConverter(; turns=1, initial_flux_Wb=0)

포트 순서는 전기 (p, n), 자기 (N, S)다. 권선 수 Nw (무차원)에 대해
mmf_N − mmf_S = Nw i [A], dφ/dt = −(v_p − v_n)/Nw [Wb/s]다.
상태 φ [Wb]는 N에서 S로 흐르는 자속이고 내부 미지수 i [A]는 p에서 n으로 흐르는 전류다.
"""
struct ElectromagneticConverter <: Component
    turns::Float64
    initial_flux_Wb::Float64

    function ElectromagneticConverter(; turns=1, initial_flux_Wb=0)
        turns = finite_magnetic_parameter(turns, "turns (Nw) [dimensionless]")
        if iszero(turns)
            throw(ArgumentError("turns (Nw) [dimensionless] must be nonzero"))
        end
        initial_flux_Wb = finite_magnetic_parameter(initial_flux_Wb, "initial_flux_Wb (phi) [Wb]")
        return new(turns, initial_flux_Wb)
    end
end

port_domains(::ElectromagneticConverter) = (Electrical, Electrical, Magnetic, Magnetic)
component_internals(::ElectromagneticConverter) = 1
component_states(::ElectromagneticConverter) = 1
initial_states(component::ElectromagneticConverter) = [component.initial_flux_Wb]

@inline function evaluate!(residual, jacobian, component::ElectromagneticConverter, view, point, mode)
    # 전류는 전기 포트에, 상태 자속은 자기 포트에 더한다.
    current_A = internal(point, view, 1)
    flux_Wb = state(point, view, 1)
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_flow!(residual, view, 3, flux_Wb)
    add_flow!(residual, view, 4, -flux_Wb)

    # 기자력 차와 권선 전류가 만족할 식을 조립한다.
    mmf_difference_A = across(point, view, 3) - across(point, view, 4)
    add_equation!(residual, view, 1, mmf_difference_A - component.turns * current_A)
    stamp_across_difference!(jacobian, view, 1, 3, 4)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -component.turns)
    return nothing
end

@inline function state_derivatives!(dx, component::ElectromagneticConverter, view, point, mode)
    voltage_V = across_difference(point, view)
    dx[view.states[1]] = -voltage_V / component.turns
    return nothing
end
