# 158. 다른 CAD의 튜토리얼 도면으로 만든 부품 13개의 질량을, 도면을 낸 사람이 준 정답과 비교한다.
# 도면과 정답: Too Tall Toby의 연습 문제 (https://build123d.readthedocs.io/en/v0.11.1/tttt.html에 모여 있다).
# 모델은 도면의 치수만 보고 만들었다. 부피 × 도면의 밀도가 도면에 적힌 허용차 안이어야 한다.
# 형상 엔진 (OpenCASCADE)이 필요하다. 환경 변수 NURI_CAD_PYTHON이 없으면 돌리지 않고, 돌리지 않았다고 적는다.
module CadTutorialBenchmark

using NuriCAD
using Printf
using Test

const TUTORIALS = joinpath(dirname(@__DIR__), "examples", "cad", "tutorials")

const STEEL = 7.8e-3      # g/mm³
const ALUMINUM = 2.7e-3
const ABS_PLASTIC = 1.02e-3
const POUND = 453.59237   # g

# 이름, 밀도 (g/mm³), 정답 (g), 도면의 허용차 (g).
# post_cap의 도면에는 허용차가 없어서, 같은 묶음의 다른 도면과 같은 1 g을 쓴다.
const PARTS = [
    ("bearing_bracket", STEEL, 797.15, 1.0),
    ("post_cap", ABS_PLASTIC, 43.09, 1.0),
    ("c_clamp", ALUMINUM, 96.13, 1.0),
    ("angle_bracket", STEEL, 310.00, 1.0),
    ("paste_sleeve", ABS_PLASTIC, 57.08, 1.0),
    ("bearing_jig", STEEL, 328.02, 1.0),
    ("flanged_hub", ALUMINUM, 372.99, 1.0),
    ("tie_plate", STEEL, 3387.06, 1.0),
    ("corner_tie", ALUMINUM, 307.23, 1.0),
    ("light_cap", ABS_PLASTIC, 211.30, 1.0),
    ("sm_hanger", STEEL, 1028.0, 10.0),
    ("curved_support", STEEL, 1294.0, 3.0),
    ("buffer_stand", STEEL, 3.92 * POUND, 0.02 * POUND),
]

@testset "158. CAD 튜토리얼" begin
    if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
        println("CAD tutorials not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
    else
        engine = OpenCascade()
        mktempdir() do directory
            # 네 개씩 함께 돌린다 (엔진은 따로 켠 프로그램이다).
            builds = asyncmap(PARTS; ntasks=4) do (name, _, _, _)
                return build_model(joinpath(TUTORIALS, "$(name).toml"); step_path=joinpath(directory, "$(name).step"), engine=engine)
            end
            for ((name, density, answer, tolerance), build) in zip(PARTS, builds)
                mass = density * build.volume_mm3
                @printf("CAD T1 %s mass_g=%.3f answer_g=%.2f difference_g=%+.3f tolerance_g=%.2f\n", name, mass, answer, mass - answer, tolerance)
                @test abs(mass - answer) <= tolerance
                @test isempty(build.warnings)
            end
        end
    end
end

end
