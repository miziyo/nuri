# 작업 404: 유량 제어 밸브 (Ball, Gate, Needle, Poppet) IL 4개, H 4개, G 3개, TL 2개, MA 3개.
# 면적 기하 식, 유량 식, 야코비안, 분야별 국부 조임과의 동치, 매개변수 검사.

# 시험용 기하 식 (블록 코드와 따로 쓴다).
function expected_gate_area(diameter_m, opening_m)
    shielded = diameter_m^2 / 2 * acos(opening_m / diameter_m) - opening_m / 2 * sqrt(diameter_m^2 - opening_m^2)
    return π * diameter_m^2 / 4 - shielded
end

expected_needle_area(diameter_m, angle_rad, opening_m) =
    π * opening_m * sin(angle_rad / 2) * (diameter_m - opening_m / 2 * sin(angle_rad))

expected_stem_area(diameter_m, angle_rad, opening_m) =
    π * opening_m * sin(angle_rad / 2) * (diameter_m + opening_m / 2 * sin(angle_rad))

function expected_sharp_ball_area(ball_radius_m, orifice_radius_m, opening_m)
    offset = sqrt(ball_radius_m^2 - orifice_radius_m^2)
    squared = (offset + opening_m)^2 + orifice_radius_m^2
    return π * orifice_radius_m * sqrt(squared) * (1 - ball_radius_m^2 / squared)
end

expected_conical_ball_area(ball_radius_m, angle_rad, opening_m) =
    π * ball_radius_m * sin(angle_rad) * opening_m + π / 2 * sin(angle_rad) * sin(angle_rad / 2) * opening_m^2

@testset "404. 유량 제어 밸브: 기하 식" begin
    geometries = (
        NuriNetwork.GateGeometry(5e-3),
        NuriNetwork.NeedleGeometry(5e-3, deg2rad(90)),
        NuriNetwork.StemPoppetGeometry(0.01, deg2rad(120)),
        NuriNetwork.SharpBallPoppetGeometry(5e-3, 3.5e-3),
        NuriNetwork.ConicalBallPoppetGeometry(5e-3, 3.5e-3, deg2rad(120)),
    )
    full_areas = (π * 5e-3^2 / 4, π * 5e-3^2 / 4, π * 0.01^2 / 4, π * 7e-3^2 / 4, π * 7e-3^2 / 4)
    for (geometry, full_area) in zip(geometries, full_areas)
        travel = NuriNetwork.geometry_travel(geometry)
        # 완전 열림에서 면적은 구멍 면적과 이어진다 (Simscape 문서의 h_max 정의).
        @test NuriNetwork.geometry_area(geometry, travel) ≈ full_area rtol = 1e-9
        @test abs(NuriNetwork.geometry_area(geometry, 0.0)) <= 1e-18
        samples = [NuriNetwork.geometry_area(geometry, travel * k / 50) for k in 0:50]
        @test all(diff(samples) .> 0)
    end
    @test NuriNetwork.geometry_area(geometries[1], 2e-3) ≈ expected_gate_area(5e-3, 2e-3) rtol = 1e-12
    @test NuriNetwork.geometry_area(geometries[2], 1e-3) ≈ expected_needle_area(5e-3, π / 2, 1e-3) rtol = 1e-12
    @test NuriNetwork.geometry_area(geometries[3], 1e-3) ≈ expected_stem_area(0.01, 2π / 3, 1e-3) rtol = 1e-12
    @test NuriNetwork.geometry_area(geometries[4], 1e-3) ≈ expected_sharp_ball_area(5e-3, 3.5e-3, 1e-3) rtol = 1e-12
    @test NuriNetwork.geometry_area(geometries[5], 1e-3) ≈ expected_conical_ball_area(5e-3, 2π / 3, 1e-3) rtol = 1e-12
    # 회전 볼: φ = 0 닫힘, φ = π/2 볼 구멍 면적, 사이는 증가.
    rotary = NuriNetwork.RotaryBallGeometry(0.0125, 0.01)
    @test NuriNetwork.geometry_area(rotary, 0.0) <= 1e-18
    @test NuriNetwork.geometry_area(rotary, π / 2) ≈ π * 0.01^2 rtol = 1e-12
    rotary_samples = [NuriNetwork.geometry_area(rotary, π / 2 * k / 50) for k in 0:50]
    @test all(diff(rotary_samples) .>= 0)
    # 매끈하게 하기를 끄면 h ≤ 0은 누설 면적, h ≥ h_max는 최대 면적 + 누설 면적이다.
    gate = geometries[1]
    @test NuriNetwork.geometric_opening_area(gate, -1e-3, 1e-10, 0) == 1e-10
    @test NuriNetwork.geometric_opening_area(gate, 1e-2, 1e-10, 0) ≈ π * 5e-3^2 / 4 + 1e-10 rtol = 1e-12
end

@testset "404. 유량 제어 밸브 (IL, H): 유량 식과 야코비안" begin
    il_cases = (
        (GateValveIL(; smoothing_factor=0), NuriNetwork.GateGeometry(5e-3), 2e-3),
        (NeedleValveIL(; smoothing_factor=0), NuriNetwork.NeedleGeometry(5e-3, π / 2), 1e-3),
        (PoppetValveIL(; smoothing_factor=0), NuriNetwork.StemPoppetGeometry(0.01, 2π / 3), 1e-3),
        (PoppetValveIL(; poppet_geometry=:round_ball, seat=:conical, smoothing_factor=0),
            NuriNetwork.ConicalBallPoppetGeometry(5e-3, 3.5e-3, 2π / 3), 1e-3),
        (BallValveIL(; smoothing_factor=0), NuriNetwork.RotaryBallGeometry(0.0125, 0.01), 0.6),
    )
    for (valve, geometry, position) in il_cases
        area = NuriNetwork.geometry_area(geometry, position) + 1e-10
        residual, _ = valve_residual(valve, [IL_HIGH_PA, IL_LOW_PA]; inputs=[position])
        expected = expected_il_orifice_flow(area, IL_HIGH_PA, IL_LOW_PA)
        @test residual[1] ≈ expected rtol = 1e-10
        @test residual[2] ≈ -expected rtol = 1e-10
        check_valve_jacobian(valve, [IL_HIGH_PA, IL_LOW_PA]; inputs=[position])
        check_valve_jacobian(valve, [IL_LOW_PA, IL_LOW_PA + 30.0]; inputs=[position], relative_step=1e-9)
    end
    h_cases = (
        (GateValveH(; smoothing_factor=0), NuriNetwork.HydraulicGateGeometry(5e-3), 2e-3),
        (NeedleValveH(; smoothing_factor=0), NuriNetwork.NeedleGeometry(5e-3, π / 2), 1e-3),
        (PoppetValveH(; smoothing_factor=0), NuriNetwork.StemPoppetGeometry(0.01, 2π / 3), 1e-3),
        (BallValveH(; smoothing_factor=0), NuriNetwork.SharpBallPoppetGeometry(5e-3, 2.5e-3), 1e-3),
    )
    for (valve, geometry, position) in h_cases
        area = NuriNetwork.geometry_area(geometry, position) + 1e-12
        residual, _ = valve_residual(valve, [5e6, 1e5]; inputs=[position])
        @test residual[1] ≈ expected_h_orifice_flow(area, 5e6 - 1e5; low_Pa=1e5, discharge=0.65) rtol = 1e-10
        check_valve_jacobian(valve, [5e6, 1e5]; inputs=[position])
    end
    # 유압 시작 열림 x₀: 입력 0에서 열림 h = x₀.
    opened = GateValveH(; initial_opening_m=2e-3, smoothing_factor=0)
    shifted, _ = valve_residual(opened, [5e6, 1e5]; inputs=[0.0])
    reference, _ = valve_residual(GateValveH(; smoothing_factor=0), [5e6, 1e5]; inputs=[2e-3])
    @test shifted ≈ reference
    @test port_domains(GateValveH()) == (Hydraulic, Hydraulic)
    @test port_domains(NeedleValveIL()) == (IsothermalLiquid, IsothermalLiquid)
end

# 분야별 밸브를 입력 일정으로 풀고, 같은 면적의 가변 국부 조임 (입력 = 면적)과 비교한다.
const DOMAIN_FLOW_VALVE_CASES = (
    (:G, BallValveG(; smoothing_factor=0), LocalRestrictionG, 0.7),
    (:TL, GateValveTL(; port_area_m2=1e-3, smoothing_factor=0), LocalRestrictionTL, 2e-3),
    (:MA, PoppetValveMA(; port_area_m2=1e-3, smoothing_factor=0), LocalRestrictionMA, 1e-3),
)

@testset "404. 유량 제어 밸브 (G, TL, MA): 같은 면적의 국부 조임과 같은 해" begin
    for (domain, valve, restriction_type, position) in DOMAIN_FLOW_VALVE_CASES
        area = NuriNetwork.geometric_opening_area(valve.geometry, position, valve.leakage_area_m2, 0)
        largest = NuriNetwork.geometry_maximum_area(valve.geometry)
        restriction = restriction_type(; minimum_area_m2=1e-12, maximum_area_m2=largest,
            area_m2=valve.flow.area_m2)
        if domain === :G || domain === :MA
            # 기체·습공기 밸브는 이상 노즐 유량 식을 쓴다 (작업 175).
            restriction = NuriNetwork.valve_nozzle(restriction)
        end
        valve_outputs = domain_orifice_outputs(domain_orifice_network(domain, valve), 0.0, position; t_end=0.1)
        reference = domain_orifice_outputs(domain_orifice_network(domain, restriction), 0.0, area; t_end=0.1)
        difference = maximum(abs, valve_outputs .- reference) / maximum(abs, reference)
        println("FLOW_VALVE_404 $domain 상대 차이 = $difference")
        @test difference <= 1e-9
    end
    # 나머지 분야별 밸브는 국소 잔차가 같은 면적의 고정 국부 조임과 같다.
    local_cases = (
        (GateValveG(), 2e-3),
        (PoppetValveG(; poppet_geometry=:round_ball), 1e-3),
        (PoppetValveTL(), 1e-3),
        (BallValveMA(), 0.9),
        (GateValveMA(), 2e-3),
    )
    for (valve, position) in local_cases
        area = NuriNetwork.geometric_opening_area(valve.geometry, position, valve.leakage_area_m2,
            valve.smoothing_factor, NuriNetwork.smooths_valve_area(valve.flow))
        fixed = NuriNetwork.fixed_area_restriction(valve.flow, area)
        @test port_domains(valve) == port_domains(fixed)
        @test component_internals(valve) == component_internals(fixed)
        @test component_inputs(valve) == 1
    end
end

@testset "404. 기체 밸브: 면적을 매끈하게 하는 꼴과 포트 면적이 작을 때의 막힘" begin
    # 면적의 비 a가 0과 1에서 떨어져 있으면 S = S_max (a − w/2)/(1 − w) + S_leak (w = f/2)다.
    gate = NuriNetwork.gate_geometry(1e-2)
    largest = π * 1e-2^2 / 4
    open_ratio = NuriNetwork.geometry_area(gate, 4e-3) / largest
    smoothed = NuriNetwork.geometric_opening_area(gate, 4e-3, 1e-10, 0.01, true)
    @test smoothed ≈ largest * (open_ratio - 0.0025) / 0.995 + 1e-10 rtol = 1e-12
    @test NuriNetwork.geometric_opening_area(gate, 2e-2, 1e-10, 0.01, true) ≈ largest + 1e-10 rtol = 1e-12
    @test NuriNetwork.geometric_opening_area(gate, -1e-3, 1e-10, 0.01, true) == 1e-10

    # 포트 면적이 밸브 면적에 가까우면 압력비 0.528보다 높은 곳에서 이미 막힌다. 유량은 막힌 값을 넘지 않는다.
    nozzle(outlet_Pa) = NuriNetwork.nozzle_valve_flow(3e5, outlet_Pa, 3.5, 3.5, 1.4, 3e-4, 4.6e-4, 0.64, 0.999)
    choked = nozzle(0.3 * 3e5)
    @test nozzle(0.6 * 3e5) ≈ choked rtol = 1e-5
    @test nozzle(0.8 * 3e5) < 0.98 * choked
    flows = [nozzle(ratio * 3e5) for ratio in 0.3:0.01:1.0]
    @test all(diff(flows) .<= 1e-6 * choked)
end

@testset "404. 유량 제어 밸브: 매개변수 검사" begin
    @test_throws ArgumentError GateValveIL(; orifice_diameter_m=0)
    @test_throws ArgumentError NeedleValveIL(; cone_angle_deg=180)
    @test_throws ArgumentError PoppetValveIL(; poppet_geometry=:round_ball, ball_diameter_m=5e-3, orifice_diameter_m=7e-3)
    @test_throws ArgumentError PoppetValveIL(; poppet_geometry=:flat)
    @test_throws ArgumentError BallValveIL(; bore_area_m2=1e-3, valve_port_area_m2=5e-4)
    @test_throws ArgumentError GateValveIL(; port_area_m2=1e-6)
    @test_throws ArgumentError GateValveIL(; leakage_area_m2=1e-3)
    @test_throws ArgumentError GateValveG(; port_area_m2=1e-6)
    @test_throws ArgumentError PoppetValveTL(; leakage_fraction=0)
    @test_throws ArgumentError GateValveH(; smoothing_factor=2)
end
