# 명령행 인자를 케이스 로딩과 등록된 솔버에 연결한다.
# 버전, 솔버 목록, 실행 결과를 기존 형식으로 출력한다.

using NuriCAD
using NuriCore
using NuriCoupling3D
using NuriCrash
using NuriFlow3D
using NuriGeometry
using NuriGrid3D
using NuriHeat
using NuriHeat3D
using NuriMultibody
using NuriNetwork
using NuriSolid3D
using NuriSystem

# 면 목록을 볼 형상: STEP·STL 파일 또는 케이스 파일의 [geometry]
function shape_from_file(path)
    extension = lowercase(splitext(path)[2])
    if extension in (".step", ".stp")
        return read_step(path)
    elseif extension == ".stl"
        return read_stl(path)
    elseif extension == ".toml"
        return shape_from_table(load_case(path).params["geometry"])
    end
    throw(ArgumentError("faces needs a .step, .stp, .stl or .toml file, got $(repr(path))"))
end

# 모델 파일로 형상 만들기 (docs/cad.md)
function model_command(args)
    if length(args) in (2, 3) && args[1] == "build"
        println(build_summary(build_model(args[2]; step_path=get(args, 3, nothing))))
    elseif length(args) == 4 && args[1] == "set"
        set_parameter!(args[2], args[3], something(tryparse(Float64, args[4]), args[4]))
        println("$(args[3]) = $(args[4]) in $(args[2])")
    elseif args == ["describe"]
        println(feature_description())
    elseif length(args) == 2 && args[1] == "describe"
        println(feature_description(args[2]))
    else
        println(stderr, "Usage: nuri.jl model build <model.toml> [output.step] | set <model.toml> <parameter> <value> | describe [feature type]")
        return 1
    end
    return 0
end

function main(args)
    if args == ["version"]
        println("Nuri ", Base.pkgversion(NuriCore))
    elseif args == ["solvers"]
        for name in available_solvers()
            println(name)
        end
    elseif length(args) == 2 && args[1] == "run"
        case = load_case(args[2])
        println("Case: ", case.name, " (", case.solver, ")")
        result = run_case(case)
        print(result_summary(case, result))
        println()
    elseif length(args) == 2 && args[1] == "faces"
        println(face_table(boundary_faces(shape_from_file(args[2]))))
    elseif !isempty(args) && args[1] == "model"
        return model_command(args[2:end])
    else
        println(stderr, "Usage: nuri.jl version | solvers | run <case.toml> | faces <file.step | file.stl | case.toml> | model build|set|describe")
        return 1
    end
    return 0
end

exit(try
    main(ARGS)
catch exception
    showerror(stderr, exception)
    println(stderr)
    1
end)
