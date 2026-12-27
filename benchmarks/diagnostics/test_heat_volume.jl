# 합성 형상의 부피 적분, 범위 추정, 잘린 경계와 부호가 섞인 가중치를 검증한다.
using Test
using NuriGeometry: Box
import NuriHeat3D as H
include("heat_volume.jl")
const V = HeatVolume

@testset "부피 온도 진단" begin
    box = Box((0.,0.,0.), (1.,1.,1.))
    problem = H.HeatProblem3D(box; conductivity_W_mK=1., initial_temperature_K=280.,
                        boundary_conditions=[H.TemperatureBC(H.AllBoundary(), 310.)])
    space_box = H.Q1Space(problem, H.uniform_heat_octree(box, 1; root_size_m=1.))
    # 선형장. 가운데 평면의 왼쪽 절반만 300 K 미만이다.
    temperatures_K = [300 + x[1] for x in space_box.node_positions]
    before = copy(temperatures_K)
    analysis = only(V.diagnose(space_box, temperatures_K; bounds=(300.,301.)))
    volume = analysis.quadrature
    @test volume.effective_m3 ≈ 1
    @test volume.below_m3 ≈ 0.5
    @test volume.above_m3 == 0
    @test volume.outside_fraction ≈ 0.5
    @test analysis.strict_inside == volume
    @test volume.min_K ≈ 300 + volume.min_m[1]
    @test volume.max_K ≈ 300 + volume.max_m[1]
    @test minimum(temperatures_K) < volume.min_K < volume.max_K < maximum(temperatures_K)
    @test temperatures_K == before
    @test ismissing(only(V.diagnose(space_box,temperatures_K)).quadrature.outside_fraction)
    parts = H.AssemblySpace([space_box, space_box])
    rows = V.diagnose(parts, [temperatures_K; temperatures_K .+ 5]; bounds=(299.,301.), names=["a","b"])
    @test V.combined(rows).outside_fraction ≈ 0.5
    @test V.combined(rows).assembly_m3 ≈ 2
    @test rows[1].quadrature.outside_fraction == 0
    @test rows[2].name == "b"
    @test rows[2].quadrature.outside_fraction ≈ 1
    @test_throws DimensionMismatch V.diagnose(parts, temperatures_K)
    @test_throws DimensionMismatch V.diagnose(space_box, temperatures_K; names=String[])
    @test_throws ArgumentError V.diagnose(space_box, fill(NaN,length(temperatures_K)))
    @test_throws ArgumentError V.diagnose(space_box, fill(true,length(temperatures_K)))
    @test_throws ArgumentError V.diagnose(space_box, temperatures_K; names="one")
    @test_throws ArgumentError V.diagnose(space_box, temperatures_K; bounds=(false, 300.0))
    @test_throws ArgumentError V.diagnose(space_box, temperatures_K; bounds=(0.0, big(10)^400))
    @test_throws ArgumentError V.combined([])
    @test_throws ArgumentError V.main(["bad.toml", "310"])
    @test_throws ArgumentError V.main(["bad.toml", "310", "300"])
    @test ismissing(V.combined(V.diagnose(space_box, temperatures_K)).outside_fraction)
    @test only(V.diagnose(space_box, temperatures_K; names=("sample",))).name == "sample"
    @test only(V.diagnose(space_box, temperatures_K; bounds=[298.0, 300.0])).quadrature.above_m3 ≈ 0.5
    for invalid in ((2.,1.), (-1.,0.), (0.,Inf), (NaN,0.), (1.,))
        @test_throws ArgumentError V.diagnose(space_box,temperatures_K; bounds=invalid)
    end
    @test V.reference(problem,true) == ((280.,310.), :constant_data)
    @test V.reference(problem,false) == ((310.,310.), :constant_data)
    hot = H.HeatProblem3D(box; conductivity_W_mK=1., source_W_m3=10.)
    @test V.reference(hot,false) == (nothing, :source_or_unknown)
    @test first(V.reference(H.HeatAssembly(["a","b"],[problem,hot]),false)) === nothing
    flux = H.HeatProblem3D(box; conductivity_W_mK=1.,
                          boundary_conditions=[H.HeatFluxBC(H.AllBoundary(), 10.)])
    @test first(V.reference(flux,false)) === nothing
    empty_problem = H.HeatProblem3D(box; conductivity_W_mK=1.)
    @test V.reference(empty_problem,false) == (nothing, :no_reference)
    variable_source = H.HeatProblem3D(box; conductivity_W_mK=1., source_W_m3=x -> 0.0)
    @test V.reference(variable_source,false) == (nothing, :source_or_unknown)
    nonuniform = H.HeatProblem3D(box; conductivity_W_mK=1., initial_temperature_K=x -> 300 + x[1])
    @test V.reference(nonuniform,true) == (nothing, :unknown_initial)
    variable_bc = H.HeatProblem3D(box; conductivity_W_mK=1.,
        boundary_conditions=[H.TemperatureBC(H.AllBoundary(), x -> 300 + x[1])])
    @test V.reference(variable_bc,false) == (nothing, :other_boundary)

    thin = Box((0.,0.,0.), (0.53,0.53,0.53))
    space = H.Q1Space(thin, H.uniform_heat_octree(thin, 2; root_size_m=1.))
    fixed = fill(373., H.node_count(space))
    cut_result = only(V.diagnose(space, fixed; bounds=(373.,373.)))
    @test cut_result.extrapolated_nodes > 0
    @test cut_result.outside_nodes > 0
    @test cut_result.outside_nodes_K == (373.,373.)
    @test_throws ArgumentError V.diagnose(space,fixed; bounds=missing)
    @test cut_result.quadrature.effective_m3 ≈ 0.53^3
    @test cut_result.quadrature.outside_fraction == 0
    @test cut_result.quadrature.min_K == cut_result.quadrature.max_K == 373.

    different_sizes = H.AssemblySpace([space_box, space])
    joined = V.diagnose(different_sizes, [temperatures_K; fixed]; bounds=(299.,301.))
    @test V.combined(joined).outside_fraction ≈ 0.53^3 / (1 + 0.53^3)
    @test V.combined(joined).assembly_m3 ≈ 1.0 + 0.53^3
    @test ismissing(V.combined(V.diagnose(different_sizes, [temperatures_K; fixed])).outside_fraction)

    # 별도 시험 공간에서 양·음·0 가중치를 섞는다.
    cut = deepcopy(space_box)
    cell = first(volume for volume in cut.quadratures if length(volume.volume_weights) >= 3)
    weights = cell.volume_weights
    weights[1] = -weights[1]
    weights[2] = 0.
    mixed = only(V.diagnose(cut,temperatures_K; bounds=(300.,301.))).quadrature
    @test mixed.negative >= 1
    @test mixed.zero >= 1
    @test mixed.negative_m3 < 0 < mixed.positive_m3
    @test mixed.effective_m3 ≈ sum(sum(piece.volume_weights) for piece in cut.quadratures)
    @test ismissing(mixed.outside_fraction)
    @test ismissing(V.combined([analysis, (; quadrature=mixed)]).outside_fraction)
    @test ismissing(mixed.above_m3)
    @test ismissing(mixed.below_m3)
    weights[1] = -100.
    @test_throws ArgumentError V.diagnose(cut,temperatures_K)
    weights[1] = Inf
    @test_throws ArgumentError V.diagnose(cut,temperatures_K)
    for piece in cut.quadratures
        fill!(piece.volume_weights, 0.0)
    end
    @test_throws ArgumentError V.diagnose(cut,temperatures_K)
    pop!(weights)
    @test_throws DimensionMismatch V.diagnose(cut,temperatures_K)
end
