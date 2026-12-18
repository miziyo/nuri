# 작업 410: Flow Divider (H), Flow Divider-Combiner (H).
# 기준값은 Simscape R2026a (ode15s, RelTol 1e-8, 기본값, Skydrol LD-4 60 °C)에서 잰 값이다.
# 회로: 유량원 q → P, A → 고정 오리피스 1e-5 m² → 탱크, B → 고정 오리피스 2e-5 m² → 탱크.

# 분배 밸브 회로를 돌려 시각 t = 0:0.01:1의 망 출력 (행: 밸브 위치들, q_A, p_P)을 반환한다.
function run_divider(divider, supply_m3_s; tolerance=1e-10)
    network = PhysicalNetwork()
    add_component!(network, "fluid", CustomHydraulicFluid(; density_kg_m3=961.8732,
        kinematic_viscosity_m2_s=7.128305e-6), "p")
    add_component!(network, "source", HydraulicFlowRateSource(; source_type=:constant, flow_rate_m3_s=supply_m3_s),
        "ground", "p")
    add_component!(network, "divider", divider, "p", "a", "b")
    add_component!(network, "sensor", HydraulicFlowRateSensor(), "a", "a2")
    add_component!(network, "pressure", HydraulicPressureSensor(), "p", "ground")
    add_component!(network, "orifice_a", FixedOrificeH(; area_m2=1e-5), "a2", "ground")
    add_component!(network, "orifice_b", FixedOrificeH(; area_m2=2e-5), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance * 1e-4); t_end=1.0,
        n_steps=100)
    return result.outputs["net"]
end

@testset "410. Flow Divider (H): 내부 절점, 스풀, 비례 분배" begin
    picks = [1, 2, 6, 11, 51, 101]
    for (supply, flows_a, positions_mm, pressures_bar) in (
            (5e-4, [1.7859e-4, 1.7983e-4, 1.8444e-4, 1.8932e-4, 1.9961e-4, 1.9978e-4],
                [0, 0.07033, 0.29870, 0.49043, 0.78188, 0.78575], [3.3980, 3.4292, 3.5623, 3.7234, 4.1022, 4.1087]),
            (1e-3, [3.5715e-4, 3.6755e-4, 4.1793e-4, 4.5320e-4, 4.5998e-4, 4.5998e-4],
                [0, 0.26959, 0.96797, 1.21419, 1.25180, 1.25180],
                [13.5906, 14.1672, 17.9058, 20.9602, 21.5785, 21.5785]))
        outputs = run_divider(FlowDividerH(), supply)
        @test outputs[1, picks] .* 1e3 ≈ positions_mm rtol = 1e-4 atol = 1e-9
        @test outputs[2, picks] ≈ flows_a rtol = 1e-4
        @test outputs[end, picks] .* 1e-5 ≈ pressures_bar rtol = 1e-4
    end
    check_valve_jacobian(FlowDividerH(), [4e5, 3e5, 2e5]; internals=[3.9e5, 3.8e5], states=[1e-3])
    @test_throws ArgumentError FlowDividerH(; hole_count=0)
end

@testset "410. Flow Divider-Combiner (H): 두 피스톤과 간격 정지" begin
    # q = 1e-3: 피스톤 A는 행정 끝 (0)에서 점성 침투로 천천히 움직인다.
    outputs = run_divider(FlowDividerCombinerH(), 1e-3; tolerance=1e-8)
    picks = [2, 6, 11, 51, 101]
    @test outputs[1, picks] .* 1e3 ≈ [0.0035, 0.0060, 0.0081, 0.0173, 0.0243] rtol = 1e-2
    @test outputs[2, picks] .* 1e3 ≈ [3.1082, 3.1417, 3.1417, 3.1417, 3.1417] rtol = 5e-4
    @test outputs[3, 51] ≈ 6.6951e-4 rtol = 1e-4
    @test outputs[end, 51] * 1e-5 ≈ 74.961 rtol = 1e-4
    # q = 5e-4: 두 가변 오리피스가 거의 닫혀 P 압력이 수천 bar까지 오른다 (Simscape도 같음).
    outputs = run_divider(FlowDividerCombinerH(), 5e-4; tolerance=1e-8)
    @test outputs[1, 101] * 1e3 ≈ -2.3907 rtol = 1e-3
    @test outputs[2, 101] * 1e3 ≈ 2.6091 rtol = 1e-3
    @test outputs[3, 101] ≈ 2.5024e-4 rtol = 1e-3
    check_valve_jacobian(FlowDividerCombinerH(), [4e5, 3e5, 2e5]; internals=[3.9e5, 3.8e5], states=[-1e-3, 3e-3])
    check_valve_jacobian(FlowDividerCombinerH(), [4e5, 3e5, 2e5]; internals=[3.9e5, 3.8e5], states=[1e-6, 5e-4])
    @test_throws ArgumentError FlowDividerCombinerH(; gap_upper_m=1e-3)
end
