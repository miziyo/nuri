# 작업 501l: 부분 충전 관 (IL)의 운동량 식 (Simscape 탐침 기록 재현), 매개변수 검사, 모드, 시험 모델 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "partially_filled_pipe_fixtures.jl"))
using .PartiallyFilledPipeFixtures

# 탐침 기록의 관 매개변수 (MATLAB probe_case의 default, other).
const PARTIALLY_FILLED_DEFAULT_PIPE = (length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5,
    gravity_m_s2=9.81, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000, turbulent_reynolds=4000,
    shape_factor=64)
const PARTIALLY_FILLED_OTHER_PIPE = (length_m=7, area_m2=0.02, hydraulic_diameter_m=0.1, elevation_drop_m=3,
    gravity_m_s2=9, added_length_m=2, roughness_m=5e-5, laminar_reynolds=1500, turbulent_reynolds=5000,
    shape_factor=60)

function partially_filled_probe_records(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_partially_filled_pipe_probe_$name.csv")
    rows = readlines(path)[2:end]
    return permutedims(reduce(hcat, [parse.(Float64, split(row, ',')) for row in rows]))
end

@testset "501l. 부분 충전 관 (IL)" begin
    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError PartiallyFilledPipeIL(; initial_level_m=6)
        @test_throws ArgumentError PartiallyFilledPipeIL(; initial_level_m=-1)
        @test_throws ArgumentError PartiallyFilledPipeIL(; turbulent_reynolds=1000)
        @test_throws ArgumentError PartiallyFilledPipeIL(; roughness_m=-1)
        @test_throws ArgumentError PartiallyFilledPipeIL(; density_pressure_Pa=0)
        pipe = PartiallyFilledPipeIL()
        @test NuriNetwork.port_domains(pipe) == (IsothermalLiquid, IsothermalLiquid)
        @test NuriNetwork.component_inputs(pipe) == 1
        @test NuriNetwork.component_outputs(pipe) == 1
        @test NuriNetwork.component_guards(pipe) == 3
        # 모드 전환: 잠김 ↔ 드러남, 부분 충전 ↔ 넘침, 부분 충전 ↔ 빈 관.
        @test NuriNetwork.next_mode(pipe, 1, 1) == 0
        @test NuriNetwork.next_mode(pipe, 2, 1) == 1
        @test NuriNetwork.next_mode(pipe, 0, 2) == 2
        @test NuriNetwork.next_mode(pipe, 2, 2) == 0
        @test NuriNetwork.next_mode(pipe, 0, 3) == 3
        @test NuriNetwork.next_mode(pipe, 3, 3) == 0
    end

    @testset "2. Simscape 탐침 기록의 운동량 식" begin
        # p_A − p_B + ρ₀ g l = Δp_f(−ṁ_B). ρ₀ = 질량/부피, ρ̄ = (ρ_A + ρ_B)/2는 기록값이다.
        for name in ("S1", "S2", "S3", "E1", "E2", "O1", "N1", "N2", "N3", "Z0", "R1")
            other = name in ("S2", "S3", "E2", "N2")
            keywords = other ? PARTIALLY_FILLED_OTHER_PIPE : PARTIALLY_FILLED_DEFAULT_PIPE
            pipe = PartiallyFilledPipeIL(; keywords..., initial_level_m=0)
            fluid = NuriNetwork.IsothermalLiquidFluid(; density_kg_m3=870, bulk_modulus_Pa=other ? 1e8 : 1.5e9,
                kinematic_viscosity_m2_s=2e-5, air_fraction=0)
            pipe = NuriNetwork.with_domain_parameters(pipe, (fluid, fluid))
            records = partially_filled_probe_records(name)
            worst = 0.0
            for row in eachrow(records)
                p_a, p_b, level, mass, volume, flow_b, rho_a, rho_b = row[2], row[3], row[5], row[6], row[7], row[9],
                    row[10], row[11]
                reference_density = volume > 0 ? mass / volume : 0.0
                friction = partially_filled_pipe_friction(pipe, -flow_b, (rho_a + rho_b) / 2, level)
                residual = p_a - p_b + reference_density * keywords.gravity_m_s2 * level - friction
                worst = max(worst, abs(residual))
            end
            @test worst < 1e-4
        end
    end

    @testset "3. 시험 모델과 기준해" begin
        for name in PARTIALLY_FILLED_PIPE_MODELS
            reference = partially_filled_pipe_reference(name)
            result = simulate(build_partially_filled_pipe_system(name),
                DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=PARTIALLY_FILLED_PIPE_END_S, n_steps=PARTIALLY_FILLED_PIPE_STEPS)
            @test partially_filled_pipe_relative_error(result.outputs["net"], reference.outputs) < 5e-8
        end
    end
end
