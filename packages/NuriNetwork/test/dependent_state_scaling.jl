# 종속 상태 검출이 큰 저항 옆의 이상 센서를 가짜 종속 상태로 보지 않는지, 진짜 제약은 남기는지 확인한다.

using NuriODE: BDF

# 입력 u1 = bias를 망 입력 1에 연결하고 마지막 시각의 출력을 반환한다.
function scaling_outputs(network, bias)
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude=0.0, bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-14)
    return simulate(system, method; t_end=0.01, n_steps=2).outputs["net"][:, end]
end

@testset "058e. 종속 상태 검출의 척도" begin
    @testset "1. 왼쪽 영공간" begin
        # 행 (KCL₁, KCL₂, 센서, 저항), 열 (p₁, p₂, q_센서, q_저항). 정칙이므로 영공간이 없다.
        for resistance in (1e10, 1e15, 1e20)
            matrix = [0.0 0.0 -1.0 0.0; 0.0 0.0 1.0 -1.0; 1.0 -1.0 0.0 0.0; 0.0 1.0 0.0 -resistance]
            @test size(NuriNetwork.left_null_space(matrix), 2) == 0
        end
        # 구조적으로 정칙이지만 수치적으로 특이한 행렬 (땅과 떨어진 병렬 커패시터의 두 행 a − b)은 제약 하나를 남긴다.
        matrix = [1.0 -1.0 0.0; 1.0 -1.0 0.0; 0.0 1.0 1e-12]
        basis = NuriNetwork.left_null_space(matrix)
        @test size(basis, 2) == 1
        @test maximum(abs, transpose(basis) * matrix) <= 1e-14 * maximum(abs, basis)
        # 구조적으로 특이한 행렬 (같은 절점에 걸린 커패시터 두 개)도 제약 하나를 남긴다.
        matrix = [1.0 0.0; 1.0 0.0]
        @test size(NuriNetwork.left_null_space(matrix), 2) == 1
    end

    @testset "2. 유량 원천 → 유량 센서 → 큰 저항" begin
        # q = u, p = R u. 058d까지는 R ≥ 1e10에서 가짜 종속 상태로 멈췄다.
        for resistance in (1e10, 1e14, 1e20)
            network = PhysicalNetwork()
            add_component!(network, "source", HydraulicFlowRateSource(), "ground", "n1")
            add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n1", "n2")
            add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=resistance), "n2", "ground")
            add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n1", "ground")
            outputs = scaling_outputs(network, 2e-6)
            @test outputs[1] ≈ 2e-6 rtol = 1e-14
            @test outputs[3] ≈ resistance * 2e-6 rtol = 1e-12
        end
    end

    @testset "3. 전류 원천 → 전류 센서 → 큰 저항" begin
        for resistance in (1e10, 1e20)
            network = PhysicalNetwork()
            add_component!(network, "source", ControlledCurrentSource(), "n1", "ground")
            add_component!(network, "current_sensor", CurrentSensor(), "n1", "n2")
            add_component!(network, "resistor", Resistor(; resistance_Ohm=resistance), "n2", "ground")
            add_component!(network, "voltage_sensor", VoltageSensor(), "n1", "ground")
            outputs = scaling_outputs(network, 3e-3)
            @test abs(outputs[1]) ≈ 3e-3 rtol = 1e-14
            @test abs(outputs[2]) ≈ resistance * 3e-3 rtol = 1e-12
        end
    end

    @testset "4. 저항 절점에 매단 유량 센서와 막음" begin
        # 058d의 처음 사례 글 배치: 관성 → n2 (저항 5e9, 질량 유량 원천) → 유량 센서 → 막음.
        network = PhysicalNetwork()
        add_component!(network, "source", HydraulicPressureSource(), "ground", "n1")
        add_component!(network, "inertia", FluidInertia(; initial_flow_rate_m3_s=1e-5), "n1", "n2")
        add_component!(network, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=5e9), "n2", "ground")
        add_component!(network, "mass_source", HydraulicMassFlowRateSource(; source_type=:constant, mass_flow_kg_s=1e-3),
            "n2", "ground")
        add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n2", "n3")
        add_component!(network, "cap", HydraulicCap(), "n3")
        outputs = scaling_outputs(network, 1e5)
        @test outputs[1] == 0
    end

    @testset "5. 등온 액체: 유량 원천 → 유량 센서 → 가는 층류 누설" begin
        # 누설 전도도 π d⁴ / (128 ν L) = 2.4e-12 kg/(s·Pa).
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirIL(), "n0")
        add_component!(network, "source", FlowRateSourceIL(), "n0", "n1")
        add_component!(network, "flow_sensor", FlowRateSensorIL(), "n1", "n2")
        add_component!(network, "leakage", LaminarLeakageIL(; diameter_m=1e-4, length_m=1), "n2", "n0")
        outputs = scaling_outputs(network, 1e-9)
        @test outputs[1] ≈ 1e-9 rtol = 1e-12
    end
end
