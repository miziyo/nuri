# 작업 060 MB4 (3D 이중 진자), MB5 (4절 링크): Simscape Multibody 기록과 관절 q, w를 비교한다.
# 기준: benchmarks/data/simscape_multibody_MB4.csv, MB5.csv (benchmarks/matlab/simscape_multibody_first_bundle.m, ode15s
# RelTol 1e-10, AbsTol 1e-12, 0~5 s 501점). 허용치: 열마다 최대 절대 차이 / max(열 최대 크기, 1) ≤ 1e-6
# (사용자 결정 2026-12-17: 절대 1e-6에서 상대 1e-6으로. MB5 크랭크가 5 s에 20 rad, 11 rad/s까지 돌아
# Simscape ode15s 자체 오차 1.9e-6이 절대 한계를 넘었다. Nuri rtol 1e-10 해는 rtol 1e-13 해와 1e-8 안).
# 기록 파일이 아직 없으면 (PC에서 MATLAB을 돌리기 전) 비교를 하지 않고 그 사실만 출력한다.
using Test, Printf
using NuriODE: DormandPrince
import NuriSystem
using NuriMultibody

include(joinpath(@__DIR__, "..", "packages", "NuriMultibody", "test", "fixtures.jl"))

const MULTIBODY_SIMSCAPE_LIMIT = 1e-6

function multibody_records(model)
    block = MultibodyMechanism(model, assemble!(model))
    system = NuriSystem.BlockSystem()
    NuriSystem.add_block!(system, "mechanism", block)
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    result = NuriSystem.simulate(system, method; t_end=5.0, n_steps=500)
    return result.outputs["mechanism"]
end

@testset "Multibody Simscape 비교" begin
    for (name, model) in (("MB4", double_pendulum_3d()), ("MB5", four_bar()))
        path = joinpath(@__DIR__, "data", "simscape_multibody_$(name).csv")
        if !isfile(path)
            println("MULTIBODY $name Simscape 기록 없음: $path (PC에서 simscape_multibody_first_bundle.m 실행)")
            continue
        end
        lines = readlines(path)
        header = split(first(lines), ',')
        table = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
        records = multibody_records(model)
        largest_difference = 0.0
        for (column, label) in enumerate(header)
            if column == 1
                continue
            end
            joint_name, quantity = split(label, '_')
            body = findfirst(joint -> joint.name == joint_name, model.joints)
            if quantity == "q"
                row = model.position_ranges[body][1]
            else
                row = model.n_positions + model.velocity_ranges[body][1]
            end
            column_difference = 0.0
            column_scale = 1.0
            for (index, values) in enumerate(table)
                column_difference = max(column_difference, abs(records[row, index] - values[column]))
                column_scale = max(column_scale, abs(values[column]))
            end
            largest_difference = max(largest_difference, column_difference / column_scale)
        end
        @printf("MULTIBODY %s simscape_relative=%.3e\n", name, largest_difference)
        @test largest_difference <= MULTIBODY_SIMSCAPE_LIMIT
    end
end
