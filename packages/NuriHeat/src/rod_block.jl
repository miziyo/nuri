# 막대 열전도 솔버를 고정 입력으로 전진시키고 θ 가중 평균 열유량을 교환한다.

"""
    HeatRodBlock(grid::UniformGrid1D, k, rho_c, area_m2, q, T0, integrator::TimeIntegrator, n_substeps)

막대의 독립 열전도 솔버를 연동 해석 블록으로 만든다.

    ρc ∂T/∂t = k ∂²T/∂x² + q(x)
    G_b = 2 k area_m2 / dx

grid의 길이는 [m], k는 [W/(m K)], rho_c는 [J/(m³ K)], area_m2는 [m²]다.
q(x)는 [W/m³], T0(x)는 [K]이며 n_substeps는 양의 정수다.
입력은 양끝 온도 [K], 출력은 직전 매크로 단계 평균 Q_left, Q_right [W]와 셀 온도 [K]다.
단면적이 유한한 양수가 아니거나 내부 단계 수가 양의 정수가 아니면 ArgumentError다.
"""
struct HeatRodBlock{Source, InitialField, IntegratorType<:TimeIntegrator} <: NuriSystem.CoSimulationBlock
    grid::UniformGrid1D
    k::Float64
    rho_c::Float64
    area_m2::Float64
    q::Source
    T0::InitialField
    integrator::IntegratorType
    n_substeps::Int
    function HeatRodBlock(grid::UniformGrid1D, k, rho_c, area_m2, q::Source,
                          T0::InitialField, integrator::IntegratorType, n_substeps) where {Source, InitialField, IntegratorType<:TimeIntegrator}
        if !isfinite(area_m2) || area_m2 <= 0
            throw(ArgumentError("area_m2 [m²] must be positive and finite"))
        end
        if !isa(n_substeps, Integer) || n_substeps < 1
            throw(ArgumentError("n_substeps must be a positive integer"))
        end
        # 기존 생성자가 열전도율과 체적 열용량의 허용 범위를 그대로 검사한다.
        steady = SteadyHeat1D(grid, k, q, 0.0, 0.0)
        problem = TransientHeat1D(steady, rho_c, T0, 1.0, 1)
        return new{Source, InitialField, IntegratorType}(grid, steady.k, problem.rho_c,
            Float64(area_m2), q, T0, integrator, Int(n_substeps))
    end
end

# 이 가변 상태는 simulate가 매번 새로 만들며 블록에는 저장하지 않는다.
mutable struct HeatRodState
    temperature_K::Vector{Float64}
    left_heat_flow_W::Float64
    right_heat_flow_W::Float64
end

"""
    n_inputs(block::HeatRodBlock)

양끝 온도 [K]의 입력 포트 수 2를 반환한다.

    u = [T_left, T_right]
"""
NuriSystem.n_inputs(::HeatRodBlock) = 2

"""
    n_outputs(block::HeatRodBlock)

평균 열유량 [W] 두 개와 셀 온도 [K]의 출력 포트 수 N+2를 반환한다.

    y = [Q_left, Q_right, T_1, …, T_N]
"""
NuriSystem.n_outputs(block::HeatRodBlock) = block.grid.N + 2

"""
    initial_cosimulation_state(block::HeatRodBlock)

셀 중심 초기 온도 [K]를 새로 표본화하고 직전 평균 열유량 [W]은 0으로 시작한다.

    T_i(0) = T0(x_i)
    Q_left(0) = Q_right(0) = 0
"""
function NuriSystem.initial_cosimulation_state(block::HeatRodBlock)
    temperature_K = Float64[block.T0(x_m) for x_m in cell_centers(block.grid)]
    return HeatRodState(temperature_K, 0.0, 0.0)
end

"""
    cosimulation_outputs!(y, block::HeatRodBlock, state)

직전 매크로 단계 평균 열유량 [W]과 현재 셀 온도 [K]를 출력에 쓴다.

    y = [Q_left, Q_right, T_1, …, T_N]
"""
function NuriSystem.cosimulation_outputs!(y, block::HeatRodBlock, state)
    y[1] = state.left_heat_flow_W
    y[2] = state.right_heat_flow_W
    y[3:end] = state.temperature_K
    return nothing
end

"""
    cosimulation_step!(state, block::HeatRodBlock, u, t, macro_dt_s)

양끝 온도 u [K]를 고정하고 t [s]에서 macro_dt_s [s]만큼 내부 상태를 전진시킨다.
내부 θ 단계마다 경계 전달 에너지 [J]를 누적하여 평균 열유량 [W]을 저장한다.

    Q_left = Σ dt G_b (T_left - θ T_1_new - (1-θ) T_1_old) / H
    Q_right = Σ dt G_b (θ T_N_new + (1-θ) T_N_old - T_right) / H
"""
function NuriSystem.cosimulation_step!(state, block::HeatRodBlock, u, t, macro_dt_s)
    steady = SteadyHeat1D(block.grid, block.k, block.q, u[1], u[2])
    dt_s = macro_dt_s / block.n_substeps
    theta_value = theta(block.integrator)
    boundary_conductance_W_K = 2 * block.k * block.area_m2 / block.grid.dx
    left_energy_J = 0.0
    right_energy_J = 0.0
    for n in 1:block.n_substeps
        old_temperature_K = state.temperature_K
        new_temperature_K = advance_heat(steady, block.rho_c, old_temperature_K, dt_s, block.integrator)
        left_temperature_K = theta_value * new_temperature_K[1] + (1 - theta_value) * old_temperature_K[1]
        right_temperature_K = theta_value * new_temperature_K[end] + (1 - theta_value) * old_temperature_K[end]
        # θ 기법의 셀 수지를 합하면 내부 면 열유속이 상쇄된다.
        # 열원이 없을 때 ΔE = dt A (θ 가중 경계 열유속의 차)이므로,
        # 같은 가중치의 평균 열유량을 교환해야 연동에서도 에너지가 보존된다.
        # 체적 열원이 있으면 여기에 dt A dx Σq가 추가된다.
        left_energy_J += dt_s * boundary_conductance_W_K * (u[1] - left_temperature_K)
        right_energy_J += dt_s * boundary_conductance_W_K * (right_temperature_K - u[2])
        state.temperature_K = new_temperature_K
    end
    state.left_heat_flow_W = left_energy_J / macro_dt_s
    state.right_heat_flow_W = right_energy_J / macro_dt_s
    return nothing
end

function required_rod_parameter(params, key)
    if !haskey(params, key)
        block_name = get(params, "name", "?")
        throw(ArgumentError("block $block_name missing key $key"))
    end
    return params[key]
end

function heat_rod_from_params(params)
    block_name = required_rod_parameter(params, "name")
    try
        grid = UniformGrid1D(required_rod_parameter(params, "L"), required_rod_parameter(params, "N"))
        k = required_rod_parameter(params, "k")
        rho_c = required_rod_parameter(params, "rho_c")
        area_m2 = required_rod_parameter(params, "area")
        initial_K = required_rod_parameter(params, "T0")
        scheme = required_rod_parameter(params, "scheme")
        substeps = required_rod_parameter(params, "substeps")
        integrator = heat_integrator_from_scheme(scheme)
        return HeatRodBlock(grid, k, rho_c, area_m2, ConstantField(get(params, "q", 0.0)),
            ConstantField(initial_K), integrator, substeps)
    catch exception
        if exception isa ArgumentError
            throw(ArgumentError("block $block_name: $(exception.msg)"))
        end
        rethrow()
    end
end
