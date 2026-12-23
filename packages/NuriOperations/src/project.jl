# 프로젝트 폴더. 조작은 이 폴더 안의 파일만 읽고 쓴다.

"""
    Project(root)

사용자가 연 프로젝트 폴더. 조작이 받는 모든 경로는 이 폴더를 기준으로 하고, 폴더 밖으로 나갈 수 없다.
"""
struct Project
    root::String

    function Project(root::AbstractString)
        if !isdir(root)
            throw(OperationError("not_found", "프로젝트 폴더가 없습니다: $(root)"))
        end
        return new(realpath(root))
    end
end

"""
    project_path(project, path) -> String

프로젝트 폴더 안의 절대 경로. 링크를 따라간 실제 자리가 폴더 밖이면 `outside_project` 오류를 던진다.
아직 없는 파일이면 있는 데까지의 상위 폴더로 검사한다.
"""
function project_path(project::Project, path::AbstractString)
    if isempty(path) || occursin('\0', path)
        throw(OperationError("invalid_path", "경로가 비었거나 쓸 수 없는 글자가 있습니다"; where=String(path)))
    end
    full = normpath(joinpath(project.root, path))
    existing = full
    missing_parts = String[]
    while !ispath(existing) && !islink(existing)
        parent = dirname(existing)
        if parent == existing
            break
        end
        pushfirst!(missing_parts, basename(existing))
        existing = parent
    end
    if islink(existing) && !ispath(existing)
        throw(OperationError("invalid_path", "끊어진 링크입니다"; where=String(path)))
    end
    real = joinpath(realpath(existing), missing_parts...)
    if real != project.root && !startswith(real, joinpath(project.root, ""))
        throw(OperationError("outside_project", "프로젝트 폴더 밖의 파일입니다"; where=String(path),
                             hint="프로젝트 폴더는 $(project.root)입니다. 파일을 이 폴더 안에 두십시오."))
    end
    return real
end

# 프로젝트 폴더에서 본 경로. 폴더 구분은 항상 '/'다 (Windows와 Linux의 결과가 같게).
shown_path(project::Project, full::AbstractString) = replace(relpath(full, project.root), '\\' => '/')

function existing_file(project::Project, path::AbstractString)
    full = project_path(project, path)
    if !isfile(full)
        throw(OperationError("not_found", "파일이 없습니다"; where=String(path), hint="프로젝트 폴더는 $(project.root)입니다."))
    end
    return full
end

# 쓰다가 멈춰도 반쯤 쓴 파일이 남지 않게, 옆에 다 쓴 다음 이름을 바꾼다.
function write_whole(path::AbstractString, content)
    mkpath(dirname(path))
    temporary = "$(path).$(randstring(8)).tmp"
    write(temporary, content)
    mv(temporary, path; force=true)
    return path
end
