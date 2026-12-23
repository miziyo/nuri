# 명령행 인자를 케이스 로딩과 등록된 솔버에 연결한다.
# 버전, 솔버 목록, 실행 결과를 기존 형식으로 출력한다.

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
    else
        println(stderr, "Usage: nuri.jl version | solvers | run <case.toml> | faces <file.step | file.stl | case.toml>")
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
