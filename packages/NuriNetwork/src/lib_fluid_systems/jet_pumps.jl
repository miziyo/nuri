# 제트 펌프의 노즐, 흡입 환상부, 혼합 목, 디퓨저. 질량 유량은 각 포트로 들어올 때 양수다.
struct JetPumpGeometry
    nozzle_m2::Float64
    throat_m2::Float64
    annulus_m2::Float64
    diffuser_ratio::Float64
    nozzle_loss::Float64
    suction_loss::Float64
    delivery_loss::Float64
    minimum_pressure_Pa::Float64
end

function JetPumpGeometry(; nozzle_area_m2=1e-4, nozzle_throat_ratio=0.25, diffuser_ratio=0.25,
        nozzle_loss=0.05, suction_loss=0.005, throat_loss=0.1, diffuser_loss=0.1,
        minimum_nozzle_pressure_Pa=1)
    nozzle = positive_area_parameter(nozzle_area_m2, :nozzle_area_m2)
    fraction = positive_liquid_parameter(nozzle_throat_ratio, :nozzle_throat_ratio)
    ratio = positive_liquid_parameter(diffuser_ratio, :diffuser_ratio)
    if fraction >= 1 || ratio > 1
        throw(ArgumentError("nozzle_throat_ratio must be < 1 and diffuser_ratio must be <= 1"))
    end
    throat = positive_area_parameter(nozzle / fraction, :throat_area_m2)
    annulus = positive_area_parameter(throat - nozzle, :annulus_area_m2)
    primary = positive_liquid_parameter(nozzle_loss, :nozzle_loss)
    secondary = positive_liquid_parameter(suction_loss, :suction_loss)
    mixing = positive_liquid_parameter(throat_loss, :throat_loss)
    expansion = positive_liquid_parameter(diffuser_loss, :diffuser_loss)
    loss = positive_liquid_parameter(mixing + expansion, :delivery_loss)
    minimum = positive_liquid_parameter(minimum_nozzle_pressure_Pa, :minimum_nozzle_pressure_Pa)
    return JetPumpGeometry(nozzle, throat, annulus, ratio, primary, secondary, loss, minimum)
end

"""
    JetPumpIL(; nozzle_area_m2=1e-4, nozzle_throat_ratio=0.25, diffuser_ratio=0.25, ...)

등온 액체 제트 펌프. 구동 A, 흡입 S, 토출 B 순이다. ṁ_A + ṁ_S + ṁ_B = 0이다.
각 입구의 동압과 마찰로 노즐 압력 p_N을 구하며, p_N은 최소 허용 압력 이상이다.
"""
struct JetPumpIL <: Component
    geometry::JetPumpGeometry
    fluid::IsothermalLiquidFluid
end

JetPumpIL(; kwargs...) = JetPumpIL(JetPumpGeometry(; kwargs...), DEFAULT_ISOTHERMAL_LIQUID)
with_domain_parameters(c::JetPumpIL, ports) = JetPumpIL(c.geometry, ports[1])
port_domains(::JetPumpIL) = (IsothermalLiquid, IsothermalLiquid, IsothermalLiquid)
component_internals(::JetPumpIL) = 4
is_linear(::JetPumpIL) = false

"""
    JetPumpTL(; nozzle_area_m2=1e-4, nozzle_throat_ratio=0.25, diffuser_ratio=0.25, ...)

열액체 제트 펌프. 구동 A, 흡입 S, 토출 B의 질량·에너지 쌍을 연결한다.
노즐에서 h(T_N, p_N) = h(T_cA, p_A), 혼합 시 Φ_A + Φ_S + Φ_B = 0이다.
역류에서도 유입 포트의 에너지가 유출 온도를 결정한다.
"""
struct JetPumpTL <: Component
    geometry::JetPumpGeometry
    fluid::ThermalLiquidFluid
end

JetPumpTL(; kwargs...) = JetPumpTL(JetPumpGeometry(; kwargs...), DEFAULT_THERMAL_LIQUID)
with_domain_parameters(c::JetPumpTL, ports) = JetPumpTL(c.geometry, ports[1])
port_domains(::JetPumpTL) = (TL_TWO_PORTS..., TL_PORT...)
port_node_suffixes(::JetPumpTL) = (TL_TWO_PORT_SUFFIXES..., TL_PORT_SUFFIXES...)
component_internals(::JetPumpTL) = 12
is_linear(::JetPumpTL) = false

function initial_internals(c::JetPumpIL)
    return [0.0, 0.0, 0.0, max(c.fluid.atmospheric_pressure_Pa, c.geometry.minimum_pressure_Pa)]
end

function initial_internals(c::JetPumpTL)
    pressure = max(c.fluid.atmospheric_pressure_Pa, c.geometry.minimum_pressure_Pa)
    temperature = c.fluid.atmospheric_temperature_K
    # ṁ_A, ṁ_S, ṁ_B, p_N, T_N, Φ 세 개, T_c 세 개, u_I.
    return [0.0, 0.0, 0.0, pressure, temperature, 0.0, 0.0, 0.0, temperature,
        temperature, temperature, tl_atmospheric_energy(c.fluid)]
end

function limit_newton_step!(c::JetPumpTL, view, point, step)
    clip_port_temperature_steps!(step, view, 3)
    for index in (5, 9, 10, 11)
        clip_newton_step!(step, view.internals[index], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    clip_newton_step!(step, view.internals[12], thermal_liquid_energy_step_limit(c.fluid))
    return nothing
end

# 원형 단면의 Re = 100에 해당하는 질량 유량으로 ṁ |ṁ|을 매끄럽게 만든다.
@inline function jet_signed_square(flow, area, viscosity)
    return flow * sqrt(flow^2 + π * area * (50 * viscosity)^2)
end

@inline function jet_inlet_drop(flow, area, loss, density, viscosity)
    signed = jet_signed_square(flow, area, viscosity)
    # 순방향에서만 면적 수축분을 동압에 더한다. 역방향에도 마찰 손실은 남는다.
    return ((0.5 + loss) * signed + 0.5 * flow^2) / (2 * density * area^2)
end

@inline function jet_residuals(geometry, pa, ps, pb, ma, ms, mb, pn, density, viscosity)
    nozzle = geometry.nozzle_m2
    annulus = geometry.annulus_m2
    throat = geometry.throat_m2
    drop_a = jet_inlet_drop(ma, nozzle, geometry.nozzle_loss, density, viscosity)
    drop_s = jet_inlet_drop(ms, annulus, geometry.suction_loss, density, viscosity)
    # 혼합 전후의 운동량 유속 차이, 디퓨저의 정압 회복, 목과 디퓨저의 마찰 순서로 더한다.
    mixing = (ma^2 / nozzle + ms^2 / annulus - mb^2 / throat) / (density * throat)
    recovery = (1 - geometry.diffuser_ratio^2) * mb^2
    friction = geometry.delivery_loss * jet_signed_square(mb, throat, viscosity)
    nozzle_pressure = pb - mixing - (recovery + friction) / (2 * density * throat^2)
    if nozzle_pressure.value < geometry.minimum_pressure_Pa
        nozzle_pressure = zero(pn) + geometry.minimum_pressure_Pa
    end
    return pa - pn - drop_a, ps - pn - drop_s, ma + ms + mb, pn - nozzle_pressure
end

@inline function jet_mass!(residual, jacobian, view, point, stride)
    for i in 1:3
        port = 1 + stride * (i - 1)
        add_flow!(residual, view, port, internal(point, view, i))
        add_jacobian!(jacobian, port_node(view, port), view.internals[i], 1.0)
    end
    return nothing
end

function evaluate!(residual, jacobian, c::JetPumpIL, view, point, mode)
    jet_mass!(residual, jacobian, view, point, 1)
    pa, ps, pb, ma, ms, mb, pn = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), internal(point, view, 1), internal(point, view, 2),
        internal(point, view, 3), internal(point, view, 4)))
    density = (liquid_density_dual(c.fluid, pa) + liquid_density_dual(c.fluid, pn)) / 2
    viscosity = density * c.fluid.kinematic_viscosity_m2_s
    equations = jet_residuals(c.geometry, pa, ps, pb, ma, ms, mb, pn, density, viscosity)
    rows = ntuple(i -> view.internals[i], 4)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), rows...)
    stamp_dual_rows!(residual, jacobian, rows, columns, equations)
    return nothing
end

@inline function jet_energy!(residual, jacobian, c, view, point)
    geometry = c.geometry
    # A의 열전도에는 노즐 입구의 목 면적을 쓴다. 압력 손실에 쓰는 노즐 출구 면적은 더 작다.
    areas = (geometry.throat_m2, geometry.annulus_m2, geometry.throat_m2 / geometry.diffuser_ratio)
    rows = view.internals
    inner_energy = internal(point, view, 12)
    for i in 1:3
        energy_port = 2i
        energy = internal(point, view, i + 5)
        add_flow!(residual, view, energy_port, energy)
        add_jacobian!(jacobian, port_node(view, energy_port), rows[i+5], 1.0)
        columns = ConvectionColumns(rows[i], rows[i+5], rows[i+8], rows[12])
        conductance = port_conductance(c.fluid, areas[i])
        evaluate_port_convection!(residual, jacobian, c.fluid, conductance, view, point, columns, 1.0,
            internal(point, view, i), energy, internal(point, view, i + 8), inner_energy,
            rows[i+5], rows[i+8], energy_port - 1, energy_port)
        residual[rows[12]] += energy
        add_jacobian!(jacobian, rows[12], rows[i+5], 1.0)
    end
    return nothing
end

function evaluate!(residual, jacobian, c::JetPumpTL, view, point, mode)
    jet_mass!(residual, jacobian, view, point, 2)
    jet_energy!(residual, jacobian, c, view, point)
    pa, ps, pb, ma, ms, mb, pn, tn, ta = seed_duals((across(point, view, 1), across(point, view, 3),
        across(point, view, 5), internal(point, view, 1), internal(point, view, 2),
        internal(point, view, 3), internal(point, view, 4), internal(point, view, 5), internal(point, view, 9)))
    fluid = c.fluid
    rho_a = tl_valid_property_dual(tl_density, fluid, pa, ta)
    rho_n = tl_valid_property_dual(tl_density, fluid, pn, tn)
    mu_a = tl_valid_property_dual(tl_dynamic_viscosity, fluid, pa, ta)
    mu_n = tl_valid_property_dual(tl_dynamic_viscosity, fluid, pn, tn)
    h_a = tl_valid_property_dual(tl_internal_energy, fluid, pa, ta) + pa / rho_a
    # 반복 중 온도가 표를 벗어나도 에너지 행의 온도 기울기를 보존해 유효 영역으로 되돌린다.
    energy = tl_internal_energy(fluid, tn.value, pn.value)
    h_n = energy.value + energy.slope_T * (tn - tn.value) + energy.slope_p * (pn - pn.value) + pn / rho_n
    pressure_rows = jet_residuals(c.geometry, pa, ps, pb, ma, ms, mb, pn, (rho_a + rho_n) / 2,
        (mu_a + mu_n) / 2)
    rows = ntuple(i -> view.internals[i], 5)
    columns = (port_node(view, 1), port_node(view, 3), port_node(view, 5), rows..., view.internals[9])
    stamp_dual_rows!(residual, jacobian, rows, columns, (pressure_rows..., h_n - h_a))
    return nothing
end

const JET_PUMP_KEYS = (nozzle_area=:nozzle_area_m2, area_ratio_nozzle_throat=:nozzle_throat_ratio,
    area_ratio_diffuser=:diffuser_ratio, loss_coeff_nozzle=:nozzle_loss, loss_coeff_secondary=:suction_loss,
    loss_coeff_throat=:throat_loss, loss_coeff_diffuser=:diffuser_loss, p_nozzle_min=:minimum_nozzle_pressure_Pa)
register_network_component!("jet_pump_il", JetPumpIL, JET_PUMP_KEYS)
register_network_component!("jet_pump_tl", JetPumpTL, JET_PUMP_KEYS)
