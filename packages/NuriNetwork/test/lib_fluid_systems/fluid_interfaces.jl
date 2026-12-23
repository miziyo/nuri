# 작업 505 유체 망 인터페이스 (TL-IL, 2P-TL, 2P-G, G-MA, 2P-MA)의 매개변수, 야코비안, 정상 출력을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "fluid_interfaces_fixtures.jl"))
using .FluidInterfacesFixtures

# 부품 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
# 국소 미지수 z = (포트 절점 값, 내부 미지수)다. properties는 포트마다의 분야 물성이다.
function fluid_interface_jacobian_mismatches(component, z, properties; inputs=Float64[])
    component = NuriNetwork.with_domain_parameters(component, properties)
    node_count = length(NuriNetwork.port_domains(component))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:node_count), (node_count + 1):N, 1:0, 1:length(inputs), 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, Float64[], inputs, 0.0), nothing)
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate_at(z, residual, jacobian)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        evaluate_at(setindex!(copy(z), z[k] + h, k), residual_plus, scratch)
        evaluate_at(setindex!(copy(z), z[k] - h, k), residual_minus, scratch)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 일정한 오른쪽 저장조 압력에서 마지막 시각의 출력을 반환한다.
function fluid_interface_steady_outputs(name, right_Pa)
    system = BlockSystem()
    add_block!(system, "u", NuriSystem.Constant(right_Pa))
    add_block!(system, "net", NetworkBlock(FluidInterfacesFixtures.build_fluid_interfaces_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.01, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "505. 유체 망 인터페이스" begin
    liquid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    isothermal = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
    hydraulic = NuriNetwork.DEFAULT_HYDRAULIC_FLUID
    steam = NuriNetwork.DEFAULT_TWO_PHASE_FLUID
    gas = NuriNetwork.DEFAULT_GAS
    air = NuriNetwork.DEFAULT_MOIST_AIR

    @testset "1. 매개변수 검사와 포트" begin
        @test_throws ArgumentError InterfaceTLIL(; interface_domain=:G)
        @test_throws ArgumentError InterfaceTLIL(; area_m2=0)
        @test_throws ArgumentError NuriNetwork.with_domain_parameters(InterfaceTLIL(; interface_temperature_K=500),
            (liquid, liquid, isothermal))
        @test_throws ArgumentError Interface2PTL(; area_m2=-1)
        @test_throws ArgumentError Interface2PG(; area_m2=0)
        @test_throws ArgumentError InterfaceGMA(; humidity_spec=:dew_point)
        @test_throws ArgumentError InterfaceGMA(; humidity_value=-0.1)
        @test_throws ArgumentError Interface2PMA(; saturation_humidity=0)
        # 습도 지정별 기본값과 입력 개수.
        @test InterfaceGMA(; humidity_spec=:wet_bulb_temperature).humidity.value == 287.0
        @test Interface2PMA().humidity.value == 0.5
        @test NuriNetwork.component_inputs(InterfaceGMA(; humidity_input=true)) == 1
        @test NuriNetwork.component_inputs(InterfaceTLIL(; temperature_spec=:controlled)) == 1
        @test NuriNetwork.port_domains(InterfaceTLIL(; interface_domain=:H))[3] === NuriNetwork.Hydraulic
        @test length(NuriNetwork.port_domains(Interface2PMA())) == 5
    end

    @testset "2. 해석 야코비안 = 중심 차분" begin
        for flow in (0.3, -0.2, 3e-5)
            z = [3.1e5, 331.3, 3.0e5, flow, 4e4, 320.0, 2.0e5]
            @test isempty(fluid_interface_jacobian_mismatches(InterfaceTLIL(; interface_temperature_K=310), z,
                (liquid, liquid, isothermal)))
            @test isempty(fluid_interface_jacobian_mismatches(InterfaceTLIL(; temperature_spec=:controlled), z,
                (liquid, liquid, isothermal); inputs=[305.0]))
            z = [3.1e5, 331.3, 2.0e5, flow, 4e4, 320.0, 2.0e5, -flow / 850]
            @test isempty(fluid_interface_jacobian_mismatches(InterfaceTLIL(; interface_domain=:H), z,
                (liquid, liquid, hydraulic)))
            z = [3.1e5, 2.1e5, 3.0e5, 320.0, flow, 1e3, -2e3]
            @test isempty(fluid_interface_jacobian_mismatches(Interface2PTL(), z, (steam, steam, liquid, liquid)))
            z = [3.1e5, 2.7e6, 3.0e5, 420.0, flow, 1e3, -2e3]
            @test isempty(fluid_interface_jacobian_mismatches(Interface2PG(), z, (steam, steam, gas, gas)))
            z = [3.1e5, 330.0, 3.0e5, 320.0, 0.004, flow, 1e3, -2e3, 1e-4]
            @test isempty(fluid_interface_jacobian_mismatches(InterfaceGMA(), z, (gas, gas, air, air, air)))
            @test isempty(fluid_interface_jacobian_mismatches(
                InterfaceGMA(; humidity_spec=:wet_bulb_temperature, humidity_input=true), z,
                (gas, gas, air, air, air); inputs=[300.0]))
            z = [3.1e5, 2.7e6, 3.0e5, 420.0, 0.004, flow, 1e3, -2e3, 1e-4]
            @test isempty(fluid_interface_jacobian_mismatches(Interface2PMA(), z, (steam, steam, air, air, air)))
        end
    end

    @testset "3. 정상 출력 = 독립 기준해 (정방향, 역방향)" begin
        limits = (I1=2e-6, I2=1e-9, I3=5e-14, I4=2e-10, I5=3e-9)
        for name in FLUID_INTERFACES_MODELS
            left_Pa = name == "I2" ? 3.0e5 : (name == "I5" ? 1.2e5 : 2.0e5)
            for right_Pa in (left_Pa - 800, left_Pa + 1300)
                outputs = fluid_interface_steady_outputs(name, right_Pa)
                reference = fluid_interfaces_reference_outputs(name, right_Pa)
                error = fluid_interfaces_relative_error(reshape(outputs, :, 1), reshape(reference, :, 1))
                @test error <= getproperty(limits, Symbol(name))
            end
        end
    end
end
