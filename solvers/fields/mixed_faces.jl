# 폐합 STL의 모서리를 공유하는 동일 평면 삼각형을 하나의 선택 단위로 묶는다.
struct MixedPatch
    triangles::Vector{Int}
    direction::Int
    area_m2::Float64
    center_m::NTuple{3,Float64}
    aliases::Vector{String}
end

function mixed_patches(shell)
    mesh = shell.mesh
    box = Geo.bounding_box(shell)
    span = maximum(Geo.box_extent(box))
    directions = Int[]
    for normal in shell.normals
        axis = argmax(abs.(normal))
        if any(i->i!=axis && abs(normal[i])>1e-10,1:3)
            invalid("경사면 또는 곡면 STL은 혼합 경계 격자에 맞지 않습니다. 축 정렬 평면이 필요합니다")
        end
        push!(directions,normal[axis]>0 ? axis : -axis)
    end
    patches = MixedPatch[]
    pending = trues(length(mesh.triangles))
    while any(pending)
        seed = findfirst(pending)
        group = [seed]
        pending[seed] = false
        direction = directions[seed]
        axis = abs(direction)
        area = 0.0
        moment = zeros(3)
        for index in group
            face = mesh.triangles[index]
            a,b,c = map(i->mesh.vertices[i],face)
            weight = Geo.norm3(Geo.cross3(b.-a,c.-a))/2
            area += weight
            moment .+= weight/3 .* (a.+b.+c)
            for other in eachindex(pending)
                if pending[other] && directions[other]==direction &&
                   count(i->i in face,mesh.triangles[other])==2
                    push!(group,other)
                    pending[other] = false
                end
            end
        end
        center = Tuple(moment./area)
        names = String[]
        end_plane = direction>0 ? box.hi[axis] : box.lo[axis]
        if abs(center[axis]-end_plane)<1e-9span
            push!(names,AUTO_FACES[2axis-(direction<0)])
        end
        push!(patches,MixedPatch(group,direction,area,center,names))
    end
    return patches
end

function mixed_hits(shell,patches,point,tolerance)
    mesh = shell.mesh
    return findall(patches) do patch
        any(patch.triangles) do index
            corners = map(i->mesh.vertices[i],mesh.triangles[index])
            projected = Geo.closest_point_on_triangle(point,corners...)
            Geo.norm3(point.-projected)<=tolerance
        end
    end
end

# z 압출재의 단면에서 외부와 이어지는 빈칸은 홈이고, 고립된 빈칸만 관통공이다.
function mark_bores!(patches,labels,mask)
    section = mask[:,:,1]
    if any(k->mask[:,:,k]!=section,axes(mask,3))
        return
    end
    exterior = falses(size(section))
    queue = CartesianIndex{2}[]
    for cell in CartesianIndices(section)
        if !section[cell] && any(i->cell[i] in (1,size(section,i)),1:2)
            exterior[cell] = true
            push!(queue,cell)
        end
    end
    for cell in queue
        for step in (CartesianIndex(1,0),CartesianIndex(-1,0),CartesianIndex(0,1),CartesianIndex(0,-1))
            other = cell+step
            if checkbounds(Bool,section,other) && !section[other] && !exterior[other]
                exterior[other] = true
                push!(queue,other)
            end
        end
    end
    for ((cell,direction),id) in labels
        axis = abs(direction)
        if axis==3
            continue
        end
        adjacent = CartesianIndex(ntuple(i->cell[i]+(axis==i ? sign(direction) : 0),2))
        if checkbounds(Bool,section,adjacent) && !exterior[adjacent] && !("hole_z" in patches[id].aliases)
            push!(patches[id].aliases,"hole_z")
        end
    end
end

function mixed_grid(shell,patches,budget; matched_n=nothing)
    box = Geo.bounding_box(shell)
    extent = Geo.box_extent(box)
    span = maximum(extent)
    # 모든 면의 지지 평면이 격자에 놓일 때만 중심 판정과 면적 보존이 가능하다.
    divisions = findfirst(1:16) do n
        h = span/n
        n>=8 && minimum(extent)>=2h-1e-10span && all(patches) do patch
            axis = abs(patch.direction)
            offset = (patch.center_m[axis]-box.lo[axis])/h
            abs(offset-round(offset))<1e-9
        end
    end
    if !isnothing(matched_n)
        divisions = matched_n
    end
    if isnothing(divisions)
        invalid("STL 평면 정렬 실패. 얇은 벽이나 구멍을 삭제하지 않습니다")
    end
    h = span/divisions
    dims = round.(Int,extent./h)
    counts = [prod(dims)*r^3 for r in (1,2,4)]
    if (isnothing(matched_n) ? last(counts) : first(counts))>budget
        invalid("세 격자의 배경 셀 예산 초과 $(last(counts))/$budget")
    end
    mesh = Solid.fitted_mesh(shell,h)
    mask = falses(dims)
    mask[mesh.active_elements] .= true
    labels = Dict{Tuple{CartesianIndex{3},Int},Int}()
    areas = zeros(length(patches))
    for (element,axis,side) in Solid.fitted_faces(mesh)
        cell = CartesianIndices(mask)[element]
        point = ntuple(i->box.lo[i]+h*(cell[i]-0.5+(i==axis ? side/2 : 0)),3)
        ids = mixed_hits(shell,patches,point,1e-8h)
        if length(ids)!=1 || patches[only(ids)].direction!=axis*side
            invalid("격자 경계의 면 또는 법선 방향 불일치")
        end
        labels[(cell,axis*side)] = only(ids)
        areas[only(ids)] += h^2
    end
    for (i,patch) in enumerate(patches)
        if !isapprox(areas[i],patch.area_m2;rtol=1e-8)
            invalid("패치 $i STL 면적 불일치")
        end
    end
    mark_bores!(patches,labels,mask)
    return (;mask,labels,counts,divisions,h,origin=box.lo)
end

function patch_choice(table,patches,shell,grid,owner)
    options = ("surface","surfaces","at")
    if count(k->haskey(table,k),options)!=1
        invalid("경계 선택은 surface, surfaces, at 중 하나만 지정하세요")
    end
    if haskey(table,"at")
        point = Tuple(vector3(table["at"],"면 위치 at (m)"))
        ids = mixed_hits(shell,patches,point,1e-8grid.h)
        if length(ids)!=1
            invalid("at 위치에 면이 없거나 모서리라서 모호합니다. 한 평면 안쪽의 점(m)을 고르세요")
        end
        return ids
    end
    if get(table,"surface",nothing)=="remaining"
        return findall(iszero,owner)
    end
    names = haskey(table,"surface") ? [table["surface"]] : table["surfaces"]
    if !(names isa AbstractVector) || isempty(names)
        invalid("빈 면 선택입니다")
    end
    ids = Int[]
    for name in names
        selected = findall(p->name in p.aliases,patches)
        if isempty(selected)
            invalid("빈 면 선택 $name. 외곽면, z 압출재의 hole_z 또는 at 위치를 확인하세요")
        elseif length(selected)>1 && name!="hole_z"
            invalid("$name 선택이 여러 면이라 모호합니다. at 위치를 쓰세요")
        end
        append!(ids,selected)
    end
    return ids
end

function mixed_law(table)
    kind = get(table,"kind","")
    names = ["name","surface","surfaces","at","kind"]
    if kind=="temperature"
        push!(names,"temperature")
        positive(table,"temperature")
    elseif kind=="convection"
        append!(names,["h","ambient"])
        positive(table,"h")
        positive(table,"ambient")
    elseif kind=="heat_flux"
        push!(names,"flux")
        number(table,"flux")
    elseif kind!="insulated"
        invalid("경계 kind는 temperature, heat_flux, insulated, convection 중 하나입니다")
    end
    allowed(table,names)
    if kind=="insulated"
        return Heat.HeatFluxBC(Heat.AllBoundary(),0.0)
    end
    return Heat.boundary_condition_from_table(table)
end

function mixed_conditions(tables,patches,shell,grid,generation)
    if !(tables isa AbstractVector) || isempty(tables) || length(tables)>length(patches)
        invalid("경계 표 누락 또는 과다. 각 패치에 조건을 한 번씩 지정하세요")
    end
    owner = zeros(Int,length(patches))
    laws = Heat.ThermalBoundaryCondition[]
    names = String[]
    for (index,table) in enumerate(tables)
        if !(table isa AbstractDict)
            invalid("각 경계는 [[boundary]] 표여야 합니다")
        end
        name = get(table,"name","")
        if !(name isa String) || isempty(strip(name)) || name in names
            invalid("경계 이름 누락 또는 중복")
        end
        if get(table,"surface",nothing)=="remaining" && index!=length(tables)
            invalid("remaining은 마지막 표에서만 쓸 수 있습니다")
        end
        ids = patch_choice(table,patches,shell,grid,owner)
        if isempty(ids)
            invalid("$name 빈 면 선택입니다")
        end
        for id in ids
            if owner[id]!=0
                invalid("$name 패치 $id 중복 지정")
            end
            owner[id] = index
        end
        push!(names,name)
        push!(laws,mixed_law(table))
    end
    if any(iszero,owner)
        missing = [patches[i].center_m for i in findall(iszero,owner)]
        invalid("경계 누락. 미지정 면 도심(m) $missing. 단열도 명시하세요")
    end
    if all(law->law isa Heat.HeatFluxBC,laws)
        total = generation*shell.volume_m3
        for (id,patch) in enumerate(patches)
            total += patch.area_m2*laws[owner[id]].flux_in_W_m2
        end
        if abs(total)>1e-12
            invalid("순유입 $(total) W, 온도나 대류 기준이 없어 정상해 없음")
        end
        invalid("전부 단열 또는 순수 열유속이면 절대온도가 정해지지 않습니다")
    end
    for (i,patch) in enumerate(patches)
        first = laws[owner[i]]
        if !(first isa Heat.TemperatureBC)
            continue
        end
        vertices = Set(v for t in patch.triangles for v in shell.mesh.triangles[t])
        for j in 1:i-1
            second = laws[owner[j]]
            if second isa Heat.TemperatureBC && first.temperature_K!=second.temperature_K
                if any(v in vertices for t in patches[j].triangles for v in shell.mesh.triangles[t])
                    invalid("맞닿은 고정 온도가 다르면 모서리 열유속이 특이해집니다")
                end
            end
        end
    end
    return (;owner,laws,names,tables)
end
