# 작업 504 축압기·탱크 (IL)의 매개변수, 압력-부피 관계, 질량 보존, 탱크 포트 식, 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "il_accumulators_fixtures.jl"))
using .ILAccumulatorsFixtures

# 부품 하나의 잔차와 야코비안. z = (포트 압력 …, 내부 ṁ …), x = (V), u는 입력이다.
function il_storage_residual(component, z, x, u)
    fluid = NuriNetwork.IsothermalLiquidFluid(; IL_ACCUMULATORS_FLUID...)
    ports = length(NuriNetwork.port_domains(component))
    component = NuriNetwork.with_domain_parameters(component, ntuple(_ -> fluid, ports))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:ports), (ports + 1):N, 1:1, 1:length(u), 1:2, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, u, 0.0), nothing)
    return residual, jacobian
end

function il_storage_jacobian_mismatches(component, z, x, u)
    N = length(z)
    _, jacobian = il_storage_residual(component, z, x, u)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = il_storage_residual(component, setindex!(copy(z), z[k] + h, k), x, u)
        residual_minus, _ = il_storage_residual(component, setindex!(copy(z), z[k] - h, k), x, u)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    allowed = 1e-6 .* (abs.(difference_jacobian) .+ 1e-6)
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

function il_storage_derivative(component, z, x, u; mode=0)
    fluid = NuriNetwork.IsothermalLiquidFluid(; IL_ACCUMULATORS_FLUID...)
    ports = length(NuriNetwork.port_domains(component))
    component = NuriNetwork.with_domain_parameters(component, ntuple(_ -> fluid, ports))
    view = NuriNetwork.LocalView(collect(1:ports), (ports + 1):length(z), 1:1, 1:length(u), 1:2, 1:0)
    dx = zeros(1)
    y = zeros(2)
    point = NuriNetwork.NetworkPoint(z, x, u, 0.0)
    NuriNetwork.state_derivatives!(dx, component, view, point, mode)
    NuriNetwork.component_outputs!(y, component, view, point, mode)
    return dx[1], y
end

@testset "504. 축압기·탱크 (IL)" begin
    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError GasChargedAccumulatorIL(; dead_volume_m3=1e-2)
        @test_throws ArgumentError GasChargedAccumulatorIL(; specific_heat_ratio=0.9)
        @test_throws ArgumentError SpringLoadedAccumulatorIL(; full_pressure_Pa=1e6)
        @test_throws ArgumentError TankIL(; inlet_heights_m=zeros(7), inlet_areas_m2=ones(7))
        @test_throws ArgumentError TankIL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01])
        @test_throws ArgumentError TankIL(; volume_spec=:tabulated, volume_table_m3=[0.0, 4.0, 3.0])
        @test_throws ArgumentError TankIL(; initial_volume_m3=-1)
        @test NuriNetwork.port_domains(TankIL(; inlet_heights_m=[0.1, 0.2, 0.3], inlet_areas_m2=[0.01, 0.01, 0.01])) ==
            (IsothermalLiquid, IsothermalLiquid, IsothermalLiquid)
        @test NuriNetwork.component_inputs(TankIL(; pressure_spec=:input)) == 1
        @test NuriNetwork.component_outputs(TankIL()) == 2
        @test NuriNetwork.component_states(GasChargedAccumulatorIL()) == 1
    end

    @testset "2. 압력-부피 관계와 시작 상태" begin
        gas = GasChargedAccumulatorIL(; initial_pressure_Pa=2e6)
        V = only(NuriNetwork.initial_states(gas))
        # p_G V_G^k = p_pr V_T^k.
        @test 1e6 * (8e-3 / (8e-3 - V))^1.4 ≈ 2e6 rtol = 1e-12
        # 아래 멈춤: V_L < 0에서 p = p_G + K_s V_L.
        pressure, slope = NuriNetwork.accumulator_pressure(gas, -1e-6)
        @test pressure ≈ 1e6 * (8e-3 / (8e-3 + 1e-6))^1.4 - 1e4 rtol = 1e-12
        @test slope ≈ 1e10 + 1.4 * 1e6 * (8e-3 / (8e-3 + 1e-6))^1.4 / (8e-3 + 1e-6) rtol = 1e-12
        spring = SpringLoadedAccumulatorIL(; initial_pressure_Pa=3.5e6)
        V = only(NuriNetwork.initial_states(spring))
        # 위 멈춤: p = p_max + (K_spring + K_s)(V_L − V_C), K_spring = 2e6/8e-3.
        @test V ≈ 8e-3 + (3.5e6 - 3e6) / (1e10 + 2e6 / 8e-3) rtol = 1e-12
        @test NuriNetwork.initial_states(SpringLoadedAccumulatorIL(; initial_liquid_volume_m3=2e-3)) == [2e-3]
    end

    @testset "3. 질량 보존" begin
        fluid = NuriNetwork.IsothermalLiquidFluid(; IL_ACCUMULATORS_FLUID...)
        V = 3e-3
        flow = 0.2
        gas = GasChargedAccumulatorIL()
        pressure, slope = NuriNetwork.accumulator_pressure(gas, V)
        derivative, _ = il_storage_derivative(gas, [pressure, flow], [V], Float64[])
        capacity = NuriNetwork.liquid_density_derivative(fluid, pressure) * V * slope +
            NuriNetwork.liquid_density(fluid, pressure)
        @test derivative ≈ flow / capacity rtol = 1e-12
        derivative, _ = il_storage_derivative(GasChargedAccumulatorIL(; dynamic_compressibility=false), [pressure, flow],
            [V], Float64[])
        @test derivative ≈ flow / NuriNetwork.liquid_density(fluid, 1e6) rtol = 1e-12
        # 탱크: 질량 상태 Ṁ = Σ ṁ, 출력 (V = M/ρ(P), L).
        tank = TankIL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01, 0.02], pressure_spec=:specified,
            tank_pressure_Pa=2e5, tank_area_m2=0.5, initial_volume_m3=0.4)
        mass = only(NuriNetwork.initial_states(NuriNetwork.with_domain_parameters(tank, (fluid, fluid))))
        @test mass ≈ 0.4 * NuriNetwork.liquid_density(fluid, 2e5) rtol = 1e-12
        derivative, outputs = il_storage_derivative(tank, [2e5, 2e5, 0.3, -0.1], [mass], Float64[])
        @test derivative ≈ 0.2 rtol = 1e-12
        @test outputs ≈ [0.4, 0.8] rtol = 1e-12
        # 빈 탱크 모드 (1)는 더 비지 않는다. 감시 함수: 모드 0은 −M, 모드 1은 Σ ṁ.
        derivative, _ = il_storage_derivative(tank, [2e5, 2e5, 0.1, -0.3], [0.0], Float64[]; mode=1)
        @test derivative == 0
        guard_view = NuriNetwork.LocalView([1, 2], 3:4, 1:1, 1:0, 1:2, 1:1)
        guard = zeros(1)
        guard_point = NuriNetwork.NetworkPoint([2e5, 2e5, 0.1, -0.3], [5.0], Float64[], 0.0)
        NuriNetwork.guards!(guard, tank, guard_view, guard_point, 0)
        @test guard[1] == -5.0
        NuriNetwork.guards!(guard, tank, guard_view, guard_point, 1)
        @test guard[1] ≈ -0.2 rtol = 1e-12
        tabulated = TankIL(; volume_spec=:tabulated, level_table_m=[0, 3, 5], volume_table_m3=[0, 4, 6])
        density = NuriNetwork.liquid_density(fluid, 101325.0)
        _, outputs = il_storage_derivative(tabulated, [1e5, 0.0], [5.0 * density], Float64[])
        @test outputs[2] ≈ 4 rtol = 1e-12
        # 끝 구간 직선 연장.
        _, outputs = il_storage_derivative(tabulated, [1e5, 0.0], [7.0 * density], Float64[])
        @test outputs[2] ≈ 6 rtol = 1e-12
    end

    @testset "4. 탱크 포트 압력" begin
        fluid = NuriNetwork.IsothermalLiquidFluid(; IL_ACCUMULATORS_FLUID...)
        tank = TankIL(; inlet_heights_m=[0.1, 1.5], inlet_areas_m2=[1e-3, 1e-3], tank_area_m2=1)
        level = 1.0
        density = NuriNetwork.liquid_density(fluid, 101325.0)
        mass = density * level
        static = 101325.0 + density * 9.81 * (level - 0.1)
        # 들어오는 흐름: p_A = P + ρ g (L − h). 포트 B는 높이 위라 p_B = P.
        residual, _ = il_storage_residual(tank, [static, 101325.0, 0.5, 0.0], [mass], Float64[])
        @test abs(residual[3]) < 1e-9
        @test abs(residual[4]) < 1e-9
        # 나가는 흐름: p_A = P + ρ g (L − h) − ṁ²/(2 ρ(P) A²).
        flow = -0.8
        port = static - 300.0
        residual, _ = il_storage_residual(tank, [port, 101325.0, flow, 0.0], [mass], Float64[])
        @test residual[3] ≈ port - static + flow^2 / (2 * density * 1e-6) rtol = 1e-12
        # 입력 압력.
        residual, _ = il_storage_residual(TankIL(; pressure_spec=:input, inlet_heights_m=[2.0]), [3e5, 0.1], [mass], [3e5])
        @test abs(residual[2]) < 1e-9
    end

    @testset "5. 야코비안" begin
        for component in (GasChargedAccumulatorIL(), SpringLoadedAccumulatorIL())
            @test isempty(il_storage_jacobian_mismatches(component, [2e6, 0.3], [2e-3], Float64[]))
        end
        tank = TankIL(; inlet_heights_m=[0.1, 0.4], inlet_areas_m2=[1e-3, 2e-3], tank_area_m2=1)
        for z in ([1.1e5, 1.05e5, 0.4, -0.7], [1.2e5, 1.0e5, -0.3, 0.6])
            @test isempty(il_storage_jacobian_mismatches(tank, z, [450.0], Float64[]))
        end
    end

    @testset "6. 시험 모델과 기준해" begin
        for name in IL_ACCUMULATORS_MODELS
            reference = il_accumulators_reference(name)
            result = simulate(build_il_accumulators_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=IL_ACCUMULATORS_END_S, n_steps=IL_ACCUMULATORS_STEPS)
            @test il_accumulators_relative_error(result.outputs["net"], reference.outputs) < 1e-7
        end
    end
end
