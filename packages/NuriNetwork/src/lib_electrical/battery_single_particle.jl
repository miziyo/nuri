# 작업 311o: Battery Single Particle (batt_lib). 전해질이 있는 단일 입자 (SPMe) 리튬 이온 전지 모델이다.
#
# 식 출처: PC에 평문으로 있는 Simscape Battery 소스를 PC 세션이 자기 말로 정리한 사양 (저장소에 넣지 않음)과,
# 그 사양만으로 따로 짠 풀이를 Simscape 블록과 비교한 결과 (충전, 방전, SEI, 도금 네 사례, 단자 전압 차 2.5e-8 V 이하).
# 개방 전압 (OCV) 표의 Simscape 기본값은 저장소에 넣지 않는다. 기본 표는 Nuri가 만든 매끈한 곡선이다.

const BSP_FARADAY = 96485.33
const BSP_FARADAY_SIDE = 96485.0
const BSP_GAS_CONSTANT = 8.314

"""
    bsp_default_ocv(electrode)

Nuri가 만든 기본 OCV 표 (39점, 정규화 화학량론 z 축)다. Simscape 기본 표가 아니다.
음극 (흑연 꼴): U = 0.08 + 0.9 e^(−20z) + 0.05 (1 − z) [V]. 양극: U = 4.3 − 0.6 z − 0.3 z⁸ [V].
"""
function bsp_default_ocv(electrode)
    points = collect(range(0.0, 1.0; length=39))
    if electrode === :anode
        return points, [0.08 + 0.9 * exp(-20 * z) + 0.05 * (1 - z) for z in points]
    end
    return points, [4.3 - 0.6 * z - 0.3 * z^8 for z in points]
end

"""
    BatterySingleParticle(; kwargs...)

Simscape Battery의 Battery Single Particle 블록이다. 포트는 (+, −, H). 전류 I는 +로 들어가면 양 (충전)이다.

상태 (순서): 음극 입자 껍질 농도 N_a개, 양극 N_c개, 전해질 칸 농도 (음극 n_a, 분리막 n_s, 양극 n_c), 온도 T,
(SEI 두께 δ), (가역 도금량 n_rev, 비가역 n_irr). 내부 미지수는 I와 H로 들어오는 열 Q_H다.

- 입자 (구 좌표 유한 차분, Δr = r/N): ċ₁ = 2D/Δr² (c₂ − c₁), ċ_k = D/Δr² [(k−1)/k c_{k−1} − 2c_k + (k+1)/k c_{k+1}],
  ċ_N = 2D/Δr² (c_{N−1} − c_N) + 2(N+1)/N (j − j_side)/(F Δr). j = J r/(3ε), J_a = I/(A L_a), J_c = −I/(A L_c).
  평균 화학량론은 가중치 k² (k < N), N(N−1)/2 (k = N)로 구한다 (전하 보존 짝).
- 전해질 (유한 체적): ε ċ_i = (오른 면 유속 − 왼 면 유속)/h_i − (1 − t₊) J_i/F. 영역 경계는 기울기 2Δc/(h_l + h_r)와
  D_as = D_a D_s/[θ D_a + (1−θ) D_s], θ = h_a/(h_a + h_s) (분리막·양극 경계도 같은 꼴). D = D_e(T) ε^b.
- 반응: i₀ = f F k(T) √(c_s (c_max − c_s) c̄_e), ξ = asinh(−J r/(6 ε i₀)) (|ξ| > 5는 sinh의 접선으로 이은 역함수),
  η_ct = (2RT/F)(ξ_c − ξ_a). 억제 계수 f는 모드 (충전/방전, I의 부호)와 표면 화학량론의 시그모이드다.
- V = U_c(z_s,c) − U_a(z_s,a) + η_Ω,c + η_Ω,a + η_ct + η_Ω,e + η_e + I R_cc + η_SEI, η_Ω,x = I L_x/(2A σ_x(T)),
  η_Ω,e = I/(2A)(L_a/κ_a + 2L_s/κ_s + L_c/κ_c), η_e = 2(1 − t₊)(RT/F) ln(c_끝/c_처음 − 1e−7).
- 열: C_th Ṫ = I [η_ct + η_e + η_Ω,e + η_mt,c − η_mt,a + I R_cc + η_Ω,c + η_Ω,a + η_SEI] + Q_H, η_mt = U(z_s) − U(z̄).
- 온도 보정은 모두 X(T) = X exp[(E/R)(1/T_ref − 1/T)].
- SEI (`sei=true`): j_SEI = F D_SEI c_s,a/δ, δ̇ = V_m j_SEI/(F ν), η_SEI = (I/S) δ/κ_SEI, S = 3 ε_a L_a A/r_a.
- 도금 (`plating=true`): φ = U_s,a + η_ct,a, j* = −2 i_pl sinh(F φ/(2RT)). j* ≥ 0이면 j_pl = j*, ṅ_rev = β S j_pl/F,
  ṅ_irr = (1 − β) S j_pl/F. j* < 0 (벗김)이면 n_rev > 0일 때 j_pl = n'/(1 + n') j* (n' = 1e8 n_rev), ṅ_rev = S j_pl/F.

OCV 표는 `ocv_axis=:normalized` (z 축) 또는 `:absolute` (x = c/c_max 축)이고 표 밖은 끝값이다. 기본 표는
[`bsp_default_ocv`](@ref) (Nuri 곡선)다. Simscape의 고장 (직렬 저항) 선택지와 범위 밖 오류 정지는 없다.
"""
struct BatterySingleParticle{P <: NamedTuple} <: Component
    p::P
    anode_ocv_points::Vector{Float64}
    anode_ocv_V::Vector{Float64}
    cathode_ocv_points::Vector{Float64}
    cathode_ocv_V::Vector{Float64}
    initial_states::Vector{Float64}
end

function bsp_positive_count(value, name)
    if value isa Integer && value >= 2
        return Int(value)
    end
    throw(ArgumentError("$name must be an integer of at least 2"))
end

function bsp_fraction(value, name)
    value = Float64(value)
    if 0 < value < 1
        return value
    end
    throw(ArgumentError("$name must be between 0 and 1"))
end

function bsp_ocv_table(points, values, name)
    points = Float64.(collect(points))
    values = Float64.(collect(values))
    if length(points) < 2 || length(points) != length(values) || any(diff(points) .<= 0)
        throw(ArgumentError("$name points must be strictly increasing and match the values"))
    end
    return points, values
end

function BatterySingleParticle(; anode_thickness_m=3.4e-5, separator_thickness_m=2.5e-5, cathode_thickness_m=8e-5,
        anode_electrolyte_cells=10, separator_electrolyte_cells=5, cathode_electrolyte_cells=10, electrode_area_m2=0.18,
        anode_particle_radius_m=5e-6, cathode_particle_radius_m=5e-8, anode_shells=10, cathode_shells=10,
        anode_volume_fraction=0.58, cathode_volume_fraction=0.374,
        anode_max_concentration_mol_m3=30555, cathode_max_concentration_mol_m3=22806,
        anode_max_stoichiometry=0.811, cathode_max_stoichiometry=0.74,
        anode_min_stoichiometry=0.0132, cathode_min_stoichiometry=0.035,
        anode_diffusivity_m2_s=3e-15, cathode_diffusivity_m2_s=5.9e-20,
        anode_conductivity_S_m=100, cathode_conductivity_S_m=0.5, current_collector_resistance_Ohm=0,
        anode_rate_constant=8.8e-14, cathode_rate_constant=2.8e-13,
        anode_electrolyte_volume_fraction=0.3874, separator_electrolyte_volume_fraction=0.45,
        cathode_electrolyte_volume_fraction=0.5725, bruggeman_exponent=1.5, electrolyte_conductivity_S_m=0.29,
        electrolyte_diffusivity_m2_s=2e-10, transference_number=0.363,
        anode_diffusivity_activation_J_mol=39000, cathode_diffusivity_activation_J_mol=35000,
        anode_conductivity_activation_J_mol=3000, cathode_conductivity_activation_J_mol=3000,
        anode_rate_activation_J_mol=13000, cathode_rate_activation_J_mol=20000,
        electrolyte_diffusivity_activation_J_mol=26600, electrolyte_conductivity_activation_J_mol=11000,
        thermal_mass_J_K=77, reference_temperature_K=298.15, initial_temperature_K=298.15, initial_soc=0.5,
        initial_electrolyte_concentration_mol_m3=1200, ocv_axis=:normalized,
        anode_ocv_points=nothing, anode_ocv_V=nothing, cathode_ocv_points=nothing, cathode_ocv_V=nothing,
        sei=false, sei_molar_volume_m3_mol=5e-3, sei_valence=2, sei_diffusivity_m2_s=1e-20, sei_conductivity_S_m=5e-6,
        sei_diffusivity_activation_J_mol=39000, sei_conductivity_activation_J_mol=39000, initial_sei_thickness_m=1e-7,
        plating=false, plating_exchange_current_A_m2=3e-4, plating_activation_J_mol=3000,
        plating_reversible_fraction=0.5)
    pos(value, name) = ee_positive_parameter(value, name)
    nonneg(value, name) = ee_nonnegative_parameter(value, name)
    if ocv_axis ∉ (:normalized, :absolute)
        throw(ArgumentError("ocv_axis must be :normalized or :absolute"))
    end
    p = (L_a=pos(anode_thickness_m, :anode_thickness_m), L_s=pos(separator_thickness_m, :separator_thickness_m),
        L_c=pos(cathode_thickness_m, :cathode_thickness_m),
        n_a=bsp_positive_count(anode_electrolyte_cells, :anode_electrolyte_cells),
        n_s=bsp_positive_count(separator_electrolyte_cells, :separator_electrolyte_cells),
        n_c=bsp_positive_count(cathode_electrolyte_cells, :cathode_electrolyte_cells),
        A=pos(electrode_area_m2, :electrode_area_m2),
        r_a=pos(anode_particle_radius_m, :anode_particle_radius_m),
        r_c=pos(cathode_particle_radius_m, :cathode_particle_radius_m),
        N_a=bsp_positive_count(anode_shells, :anode_shells), N_c=bsp_positive_count(cathode_shells, :cathode_shells),
        eps_a=bsp_fraction(anode_volume_fraction, :anode_volume_fraction),
        eps_c=bsp_fraction(cathode_volume_fraction, :cathode_volume_fraction),
        cmax_a=pos(anode_max_concentration_mol_m3, :anode_max_concentration_mol_m3),
        cmax_c=pos(cathode_max_concentration_mol_m3, :cathode_max_concentration_mol_m3),
        xmax_a=bsp_fraction(anode_max_stoichiometry, :anode_max_stoichiometry),
        xmax_c=bsp_fraction(cathode_max_stoichiometry, :cathode_max_stoichiometry),
        xmin_a=bsp_fraction(anode_min_stoichiometry, :anode_min_stoichiometry),
        xmin_c=bsp_fraction(cathode_min_stoichiometry, :cathode_min_stoichiometry),
        D_a=pos(anode_diffusivity_m2_s, :anode_diffusivity_m2_s), D_c=pos(cathode_diffusivity_m2_s, :cathode_diffusivity_m2_s),
        sigma_a=pos(anode_conductivity_S_m, :anode_conductivity_S_m),
        sigma_c=pos(cathode_conductivity_S_m, :cathode_conductivity_S_m),
        R_cc=nonneg(current_collector_resistance_Ohm, :current_collector_resistance_Ohm),
        k_a=pos(anode_rate_constant, :anode_rate_constant), k_c=pos(cathode_rate_constant, :cathode_rate_constant),
        epse_a=bsp_fraction(anode_electrolyte_volume_fraction, :anode_electrolyte_volume_fraction),
        epse_s=bsp_fraction(separator_electrolyte_volume_fraction, :separator_electrolyte_volume_fraction),
        epse_c=bsp_fraction(cathode_electrolyte_volume_fraction, :cathode_electrolyte_volume_fraction),
        b=pos(bruggeman_exponent, :bruggeman_exponent), kappa=pos(electrolyte_conductivity_S_m, :electrolyte_conductivity_S_m),
        D_e=pos(electrolyte_diffusivity_m2_s, :electrolyte_diffusivity_m2_s),
        t_plus=bsp_fraction(transference_number, :transference_number),
        E_Da=nonneg(anode_diffusivity_activation_J_mol, :anode_diffusivity_activation_J_mol),
        E_Dc=nonneg(cathode_diffusivity_activation_J_mol, :cathode_diffusivity_activation_J_mol),
        E_sa=nonneg(anode_conductivity_activation_J_mol, :anode_conductivity_activation_J_mol),
        E_sc=nonneg(cathode_conductivity_activation_J_mol, :cathode_conductivity_activation_J_mol),
        E_ka=nonneg(anode_rate_activation_J_mol, :anode_rate_activation_J_mol),
        E_kc=nonneg(cathode_rate_activation_J_mol, :cathode_rate_activation_J_mol),
        E_De=nonneg(electrolyte_diffusivity_activation_J_mol, :electrolyte_diffusivity_activation_J_mol),
        E_kappa=nonneg(electrolyte_conductivity_activation_J_mol, :electrolyte_conductivity_activation_J_mol),
        C_th=pos(thermal_mass_J_K, :thermal_mass_J_K), T_ref=pos(reference_temperature_K, :reference_temperature_K),
        absolute_axis=ocv_axis === :absolute, sei=Bool(sei), plating=Bool(plating),
        V_m=pos(sei_molar_volume_m3_mol, :sei_molar_volume_m3_mol), nu=pos(sei_valence, :sei_valence),
        D_sei=pos(sei_diffusivity_m2_s, :sei_diffusivity_m2_s), kappa_sei=pos(sei_conductivity_S_m, :sei_conductivity_S_m),
        E_Dsei=nonneg(sei_diffusivity_activation_J_mol, :sei_diffusivity_activation_J_mol),
        E_kappasei=nonneg(sei_conductivity_activation_J_mol, :sei_conductivity_activation_J_mol),
        i_pl=pos(plating_exchange_current_A_m2, :plating_exchange_current_A_m2),
        E_pl=nonneg(plating_activation_J_mol, :plating_activation_J_mol),
        beta=bsp_fraction(plating_reversible_fraction, :plating_reversible_fraction))
    if p.xmin_a >= p.xmax_a || p.xmin_c >= p.xmax_c
        throw(ArgumentError("minimum stoichiometry must be less than maximum stoichiometry"))
    end
    soc = Float64(initial_soc)
    if soc < 0 || soc > 1
        throw(ArgumentError("initial_soc must be between 0 and 1"))
    end
    default_a = bsp_default_ocv(:anode)
    default_c = bsp_default_ocv(:cathode)
    a_points, a_values = bsp_ocv_table(something(anode_ocv_points, default_a[1]), something(anode_ocv_V, default_a[2]),
        :anode_ocv)
    c_points, c_values = bsp_ocv_table(something(cathode_ocv_points, default_c[1]),
        something(cathode_ocv_V, default_c[2]), :cathode_ocv)
    # 시작 상태: 농도 균일, 음극 z = SOC, 양극 z = 1 − SOC − (부반응 리튬)/(양극 용량).
    side_mol = 0.0
    surface_m2 = 3 * p.eps_a * p.L_a * p.A / p.r_a
    delta0 = pos(initial_sei_thickness_m, :initial_sei_thickness_m)
    if p.sei
        side_mol += surface_m2 * delta0 * p.nu / p.V_m
    end
    z_c = 1 - soc - side_mol / (p.L_c * p.A * p.eps_c * p.cmax_c * (p.xmax_c - p.xmin_c))
    c_a0 = p.cmax_a * (p.xmin_a + soc * (p.xmax_a - p.xmin_a))
    c_c0 = p.cmax_c * (p.xmin_c + z_c * (p.xmax_c - p.xmin_c))
    states = vcat(fill(c_a0, p.N_a), fill(c_c0, p.N_c),
        fill(Float64(pos(initial_electrolyte_concentration_mol_m3, :initial_electrolyte_concentration_mol_m3)),
            p.n_a + p.n_s + p.n_c), [Float64(pos(initial_temperature_K, :initial_temperature_K))])
    if p.sei
        push!(states, delta0)
    end
    if p.plating
        append!(states, (0.0, 0.0))
    end
    return BatterySingleParticle(p, a_points, a_values, c_points, c_values, states)
end

port_domains(::BatterySingleParticle) = (Electrical, Electrical, Thermal)
component_internals(::BatterySingleParticle) = 2
component_states(component::BatterySingleParticle) = length(component.initial_states)
initial_states(component::BatterySingleParticle) = copy(component.initial_states)
is_linear(::BatterySingleParticle) = false
has_state_dependent_coefficients(::BatterySingleParticle) = true
component_guards(::BatterySingleParticle) = 1
guard_directions(::BatterySingleParticle) = (0,)
# 모드 0 = 방전, 1 = 충전. I = 0이면 앞 모드를 유지한다.
next_mode(::BatterySingleParticle, mode, guard) = 1 - mode

function settled_mode(::BatterySingleParticle, view, point, mode)
    current_A = internal(point, view, 1)
    if current_A > 0
        return 1
    elseif current_A < 0
        return 0
    end
    return mode
end

@inline function guards!(values, ::BatterySingleParticle, view, point, mode)
    values[view.guards[1]] = internal(point, view, 1)
    return nothing
end

bsp_temperature_index(component::BatterySingleParticle) = component.p.N_a + component.p.N_c + component.p.n_a +
    component.p.n_s + component.p.n_c + 1
momentum_states(component::BatterySingleParticle) = (bsp_temperature_index(component),)

@inline bsp_arrhenius(value, activation_J_mol, reference_K, temperature_K) =
    value * exp(activation_J_mol / BSP_GAS_CONSTANT * (1 / reference_K - 1 / temperature_K))

# sinh의 |ξ| ≤ 5 구간 역함수와 그 밖의 접선 연장.
function bsp_asinh(q)
    limit = sinh(5.0)
    if abs(q) <= limit
        return asinh(q)
    end
    return sign(q) * (5 + (abs(q) - limit) / cosh(5.0))
end

@inline bsp_sigmoid(u) = 1 / (1 + exp(-u / 0.0005))

# 입자 평균 농도 (가중치 k², 끝 N(N−1)/2).
function bsp_particle_mean(x, offset, count)
    total = 0.0
    weight_sum = 0.0
    for k in 1:count
        weight = k < count ? Float64(k^2) : count * (count - 1) / 2
        total += weight * x[offset + k]
        weight_sum += weight
    end
    return total / weight_sum
end

function bsp_ocv(component::BatterySingleParticle, electrode, concentration)
    p = component.p
    if electrode === :anode
        x = concentration / p.cmax_a
        axis = p.absolute_axis ? x : (x - p.xmin_a) / (p.xmax_a - p.xmin_a)
        return ee_table_value(component.anode_ocv_points, component.anode_ocv_V, axis, :clamp)[1]
    end
    x = concentration / p.cmax_c
    axis = p.absolute_axis ? x : (x - p.xmin_c) / (p.xmax_c - p.xmin_c)
    return ee_table_value(component.cathode_ocv_points, component.cathode_ocv_V, axis, :clamp)[1]
end

"""
    battery_single_particle_terms(component, x, current_A, mode)

상태 벡터 x (부품 상태만, 순서는 docstring)와 전류 I, 모드에서 단자 전압과 중간 값을 NamedTuple로 돌려준다.
"""
function battery_single_particle_terms(component::BatterySingleParticle, x, current_A, mode)
    p = component.p
    temperature_K = x[bsp_temperature_index(component)]
    thermal_V = BSP_GAS_CONSTANT * temperature_K / BSP_FARADAY
    offset_c = p.N_a
    offset_e = p.N_a + p.N_c
    surface_a = x[p.N_a]
    surface_c = x[offset_c + p.N_c]
    U_a = bsp_ocv(component, :anode, surface_a)
    U_c = bsp_ocv(component, :cathode, surface_c)
    mass_a = U_a - bsp_ocv(component, :anode, bsp_particle_mean(x, 0, p.N_a))
    mass_c = U_c - bsp_ocv(component, :cathode, bsp_particle_mean(x, offset_c, p.N_c))
    ohm_a = current_A * p.L_a / (2 * p.A * bsp_arrhenius(p.sigma_a, p.E_sa, p.T_ref, temperature_K))
    ohm_c = current_A * p.L_c / (2 * p.A * bsp_arrhenius(p.sigma_c, p.E_sc, p.T_ref, temperature_K))
    # 전해질 평균 농도와 전도도.
    mean_e_a = sum(x[offset_e + i] for i in 1:p.n_a) / p.n_a
    mean_e_c = sum(x[offset_e + p.n_a + p.n_s + i] for i in 1:p.n_c) / p.n_c
    kappa = bsp_arrhenius(p.kappa, p.E_kappa, p.T_ref, temperature_K)
    ohm_e = current_A / (2 * p.A) * (p.L_a / (kappa * p.epse_a^p.b) + 2 * p.L_s / (kappa * p.epse_s^p.b) +
        p.L_c / (kappa * p.epse_c^p.b))
    first_e = x[offset_e + 1]
    last_e = x[offset_e + p.n_a + p.n_s + p.n_c]
    eta_e = 2 * (1 - p.t_plus) * thermal_V * log(last_e / first_e - 1e-7)
    # 반응 속도: 억제 계수 (x_s는 정규화하지 않은 표면 값).
    xs_a = surface_a / p.cmax_a
    xs_c = surface_c / p.cmax_c
    if mode == 1
        f_a = bsp_sigmoid(0.9998 - xs_a)
        f_c = bsp_sigmoid(xs_c - 0.002)
    else
        f_a = bsp_sigmoid(xs_a - 0.005)
        f_c = bsp_sigmoid(0.995 - xs_c)
    end
    J_a = current_A / (p.A * p.L_a)
    J_c = -current_A / (p.A * p.L_c)
    i0_a = f_a * BSP_FARADAY * bsp_arrhenius(p.k_a, p.E_ka, p.T_ref, temperature_K) *
        sqrt(max(surface_a * (p.cmax_a - surface_a) * mean_e_a, 0.0))
    i0_c = f_c * BSP_FARADAY * bsp_arrhenius(p.k_c, p.E_kc, p.T_ref, temperature_K) *
        sqrt(max(surface_c * (p.cmax_c - surface_c) * mean_e_c, 0.0))
    xi_a = bsp_asinh(-J_a * p.r_a / (6 * p.eps_a * i0_a))
    xi_c = bsp_asinh(-J_c * p.r_c / (6 * p.eps_c * i0_c))
    ct_a = 2 * thermal_V * xi_a
    ct_c = 2 * thermal_V * xi_c
    eta_ct = ct_c - ct_a
    surface_m2 = 3 * p.eps_a * p.L_a * p.A / p.r_a
    eta_sei = 0.0
    side_sei = 0.0
    index = bsp_temperature_index(component)
    if p.sei
        delta = x[index + 1]
        eta_sei = current_A / surface_m2 * delta / bsp_arrhenius(p.kappa_sei, p.E_kappasei, p.T_ref, temperature_K)
        side_sei = BSP_FARADAY_SIDE * bsp_arrhenius(p.D_sei, p.E_Dsei, p.T_ref, temperature_K) * surface_a / delta
        index += 1
    end
    side_plating = 0.0
    plating_rates = (0.0, 0.0)
    if p.plating
        reversible_mol = x[index + 1]
        potential_V = U_a + ct_a
        candidate = -2 * bsp_arrhenius(p.i_pl, p.E_pl, p.T_ref, temperature_K) *
            sinh(BSP_FARADAY_SIDE * potential_V / (2 * BSP_GAS_CONSTANT * temperature_K))
        if candidate >= 0
            side_plating = candidate
            plating_rates = (p.beta * surface_m2 * candidate / BSP_FARADAY_SIDE,
                (1 - p.beta) * surface_m2 * candidate / BSP_FARADAY_SIDE)
        elseif reversible_mol > 0
            scaled = 1e8 * reversible_mol
            side_plating = scaled / (1 + scaled) * candidate
            plating_rates = (surface_m2 * side_plating / BSP_FARADAY_SIDE, 0.0)
        end
    end
    voltage_V = U_c - U_a + ohm_c + ohm_a + eta_ct + ohm_e + eta_e + current_A * p.R_cc + eta_sei
    heat_W = current_A * (eta_ct + eta_e + ohm_e + mass_c - mass_a + current_A * p.R_cc + ohm_c + ohm_a + eta_sei)
    return (voltage_V=voltage_V, heat_W=heat_W, J_a=J_a, J_c=J_c, side_sei=side_sei, side_plating=side_plating,
        plating_rates=plating_rates, temperature_K=temperature_K)
end

# 부품 상태만 모은 벡터.
bsp_local_states(component::BatterySingleParticle, view, point) =
    [state(point, view, k) for k in 1:component_states(component)]

@inline function evaluate!(residual, jacobian, component::BatterySingleParticle, view, point, mode)
    current_A = internal(point, view, 1)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    x = bsp_local_states(component, view, point)
    terms = battery_single_particle_terms(component, x, current_A, mode)
    add_equation!(residual, view, 1, across_difference(point, view) - terms.voltage_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    step_A = 1e-6 * max(1.0, abs(current_A))
    shifted = battery_single_particle_terms(component, x, current_A + step_A, mode)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -(shifted.voltage_V - terms.voltage_V) / step_A)
    # 열 포트 H: 들어오는 열 Q_H, T_H = T.
    heat_W = internal(point, view, 2)
    add_flow!(residual, view, 3, heat_W)
    add_jacobian!(jacobian, port_node(view, 3), view.internals[2], 1.0)
    add_equation!(residual, view, 2, across(point, view, 3) - terms.temperature_K)
    add_jacobian!(jacobian, view.internals[2], port_node(view, 3), 1.0)
    return nothing
end

"""
    battery_single_particle_rates!(dx, component, x, current_A, heat_in_W, mode)

부품 상태 x의 시간 미분을 dx (같은 길이)에 쓴다.
"""
function battery_single_particle_rates!(dx, component::BatterySingleParticle, x, current_A, heat_in_W, mode)
    p = component.p
    terms = battery_single_particle_terms(component, x, current_A, mode)
    temperature_K = terms.temperature_K
    # 입자.
    for (offset, count, radius, diffusivity, activation, flux, side, eps) in
            ((0, p.N_a, p.r_a, p.D_a, p.E_Da, terms.J_a, terms.side_sei + terms.side_plating, p.eps_a),
             (p.N_a, p.N_c, p.r_c, p.D_c, p.E_Dc, terms.J_c, 0.0, p.eps_c))
        step = radius / count
        rate = bsp_arrhenius(diffusivity, activation, p.T_ref, temperature_K) / step^2
        j = flux * radius / (3 * eps)
        dx[offset + 1] = 2 * rate * (x[offset + 2] - x[offset + 1])
        for k in 2:(count - 1)
            dx[offset + k] = rate * ((k - 1) / k * x[offset + k - 1] - 2 * x[offset + k] + (k + 1) / k * x[offset + k + 1])
        end
        dx[offset + count] = 2 * rate * (x[offset + count - 1] - x[offset + count]) +
            2 * (count + 1) / count * (j - side) / (BSP_FARADAY * step)
    end
    # 전해질.
    offset = p.N_a + p.N_c
    cells = p.n_a + p.n_s + p.n_c
    diffusivity = bsp_arrhenius(p.D_e, p.E_De, p.T_ref, temperature_K)
    region(i) = i <= p.n_a ? 1 : (i <= p.n_a + p.n_s ? 2 : 3)
    widths = (p.L_a / p.n_a, p.L_s / p.n_s, p.L_c / p.n_c)
    region_D = (diffusivity * p.epse_a^p.b, diffusivity * p.epse_s^p.b, diffusivity * p.epse_c^p.b)
    region_eps = (p.epse_a, p.epse_s, p.epse_c)
    region_J = (terms.J_a, 0.0, terms.J_c)
    function face_flux(i)
        left = region(i)
        right = region(i + 1)
        difference = x[offset + i + 1] - x[offset + i]
        if left == right
            return region_D[left] * difference / widths[left]
        end
        theta = widths[left] / (widths[left] + widths[right])
        D_face = region_D[left] * region_D[right] / (theta * region_D[left] + (1 - theta) * region_D[right])
        return D_face * 2 * difference / (widths[left] + widths[right])
    end
    for i in 1:cells
        r = region(i)
        right_flux = i < cells ? face_flux(i) : 0.0
        left_flux = i > 1 ? face_flux(i - 1) : 0.0
        dx[offset + i] = ((right_flux - left_flux) / widths[r] - (1 - p.t_plus) * region_J[r] / BSP_FARADAY) /
            region_eps[r]
    end
    index = offset + cells + 1
    dx[index] = (terms.heat_W + heat_in_W) / p.C_th
    if p.sei
        index += 1
        dx[index] = p.V_m * terms.side_sei / (BSP_FARADAY_SIDE * p.nu)
    end
    if p.plating
        dx[index + 1] = terms.plating_rates[1]
        dx[index + 2] = terms.plating_rates[2]
    end
    return dx
end

@inline function state_derivatives!(dx, component::BatterySingleParticle, view, point, mode)
    x = bsp_local_states(component, view, point)
    rates = similar(x)
    battery_single_particle_rates!(rates, component, x, internal(point, view, 1), internal(point, view, 2), mode)
    for k in eachindex(rates)
        dx[view.states[k]] = rates[k]
    end
    return nothing
end
