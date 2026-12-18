# 작업 301b: SPICE 다항식 제어 원천의 항 순서, 기울기, 포트와 내부 미지수, 매개변수 검사를 검증한다.

@testset "301b SPICE 다항식 제어 원천" begin
    @testset "1. 항 순서" begin
        @test spice_polynomial_exponents(1, 4) == [(0, 0), (1, 0), (2, 0), (3, 0)]
        @test spice_polynomial_exponents(2, 7) == [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2), (3, 0)]
    end

    @testset "2. 값과 기울기" begin
        source = PVCVS2(; coefficients=[0.1, 1.0, -0.5, 0.2, 0.3, 0.1])
        value, first_slope, second_slope = polynomial_output(source, 2.0, 3.0)
        @test value ≈ 0.1 + 2.0 - 1.5 + 0.8 + 1.8 + 0.9
        @test first_slope ≈ 1.0 + 0.4 * 2.0 + 0.3 * 3.0
        @test second_slope ≈ -0.5 + 0.3 * 2.0 + 0.2 * 3.0
    end

    @testset "3. 포트와 내부 미지수" begin
        # 부품, 포트 수, 내부 미지수 수 (전류 제어 단락 + 전압 출력 전류).
        components = ((PVCVS(), 4, 1), (PVCCS(), 4, 0), (PCCVS(), 4, 2), (PCCCS(), 4, 1),
            (PVCVS2(), 6, 1), (PVCCS2(), 6, 0), (PCCVS2(), 6, 3), (PCCCS2(), 6, 2))
        for (component, ports, internals) in components
            @test length(port_domains(component)) == ports
            @test component_internals(component) == internals
        end
        @test_throws ArgumentError PolynomialControlledSource(; control=:power)
        @test_throws ArgumentError PolynomialControlledSource(; control_count=3)
        @test_throws ArgumentError PVCVS(; coefficients=Float64[])
        @test_throws ArgumentError PVCVS(; coefficients=[NaN])
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "e", "type" => "pccvs2", "nodes" => ["a", "b", "c", "d", "e", "f"],
            "P" => [0.0, 2.0, 3.0])
        source = NuriNetwork.network_component_from_params(params)
        @test source.control === :current
        @test source.coefficients == [0.0, 2.0, 3.0]
    end
end
