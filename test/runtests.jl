# 전체 패키지와 CLI를 실행하여 통합 동작을 검증한다.
# 벤치마크 실행 여부와 수렴 차수 출력도 확인한다.

using Test

const ROOT = dirname(@__DIR__)

function check_cli(cli, args, expected_code, expected_text)
    output = IOBuffer()
    command = `$(Base.julia_cmd()) --startup-file=no --project=$ROOT $cli $args`
    process = run(pipeline(ignorestatus(command), stdout=output, stderr=output))
    @test process.exitcode == expected_code
    @test occursin(expected_text, String(take!(output)))
end

@testset "전체 패키지 검증" begin
    for package in sort(readdir(joinpath(ROOT, "packages")))
        tests = joinpath(ROOT, "packages", package, "test", "runtests.jl")
        if isfile(tests)
            # 패키지마다 따로 모듈에서 돌려, 다른 패키지가 내보낸 같은 이름 (Sphere, cell_center 등)과 부딪히지 않게 한다.
            sandbox = Module(Symbol(package, "Tests"))
            Core.eval(sandbox, :(include(path) = Base.include($sandbox, path)))
            Base.include(sandbox, tests)
        end
    end
end

@testset "명령행 정상·오류 경로" begin
    mktempdir() do directory
        case_path = joinpath(directory, "case with spaces.toml")
        write(case_path, "[case]\nname = \"cli_sample\"\nsolver = \"echo\"\n[parameters]\nlength_m = 1.0\n")
        cli = joinpath(ROOT, "bin", "nuri.jl")
        @testset "버전" begin
            check_cli(cli, ["version"], 0, "0.1.0")
        end
        @testset "솔버 목록" begin
            check_cli(cli, ["solvers"], 0, "echo")
        end
        @testset "공백을 포함한 케이스 경로" begin
            check_cli(cli, ["run", case_path], 0, "cli_sample")
        end
        @testset "알 수 없는 명령" begin
            check_cli(cli, ["unknown"], 1, "Usage:")
        end
        @testset "명령 생략" begin
            check_cli(cli, String[], 1, "Usage:")
        end
        @testset "실행 경로 생략" begin
            check_cli(cli, ["run"], 1, "Usage:")
        end
    end
end

@testset "벤치마크 실행과 수렴 차수 출력" begin
    output = IOBuffer()
    runner = joinpath(ROOT, "benchmarks", "run.jl")
    command = `$(Base.julia_cmd()) --startup-file=no --project=$ROOT $runner`
    process = run(pipeline(ignorestatus(command), stdout=output, stderr=output))
    @test process.exitcode == 0
    @test occursin("Observed orders:", String(take!(output)))
end

@testset "열회로망 RC 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "thermal_rc.toml")
    check_cli(cli, ["run", case_path], 0, "room:1 = ")
end

@testset "BDF 열회로망 RC 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "thermal_rc_bdf.toml")
    check_cli(cli, ["run", case_path], 0, "room:1 = ")
end

@testset "NDF 열회로망 RC 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "thermal_rc_ndf.toml")
    check_cli(cli, ["run", case_path], 0, "room:1 = ")
end

@testset "DOPRI5 열회로망 RC 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "thermal_rc_dopri5.toml")
    check_cli(cli, ["run", case_path], 0, "room:1 = ")
end

@testset "C21 상태 이벤트 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    examples = joinpath(ROOT, "examples", "system")
    check_cli(cli, ["run", joinpath(examples, "bouncing_ball.toml")], 0, "events = 243")
    check_cli(cli, ["run", joinpath(examples, "bouncing_ball_contact.toml")], 0, "events = ")
end

include("cleanup.jl")

@testset "복사 차폐 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "radiation_shield.toml")
    check_cli(cli, ["run", case_path], 0, "shield:1 = ")
end

@testset "막대와 탱크 연동 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "rod_tank.toml")
    check_cli(cli, ["run", case_path], 0, "tank:1 = ")
end

@testset "대수 루프 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    case_path = joinpath(ROOT, "examples", "system", "algebraic_loop.toml")
    check_cli(cli, ["run", case_path], 0, "x:1 = ")
end

@testset "생성한 6×6 열 격자 명령행 실행" begin
    cli = joinpath(ROOT, "bin", "nuri.jl")
    generator = joinpath(ROOT, "examples", "system", "make_heat_grid_case.jl")
    mktempdir() do directory
        path = joinpath(directory, "grid.toml")
        run(`$(Base.julia_cmd()) --startup-file=no --project=$ROOT $generator 6 $path`)
        check_cli(cli, ["run", path], 0, "grid:36 = ")
    end
end
