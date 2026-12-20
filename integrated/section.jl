# 실제 셀·요소 중심값을 XY 평면에 표시한다. 비활성 칸을 보간하지 않는다.
function sample_plane(ids,origin,h,name,unit,evaluate)
    layer = cld(size(ids,3),2)
    z = origin[3]+(layer-0.5)*h
    values = fill(NaN,size(ids,1),size(ids,2))
    for cell in CartesianIndices(values)
        id = ids[cell,layer]
        if id>0
            values[cell] = evaluate(id)
            isfinite(values[cell]) || error("단면 비유한 값")
        end
    end
    return (;values,z,origin,h,name,unit)
end

function section_data(results)
    mac = results["flow"].result
    heat = results["heat"]
    mech = results["load"]
    f,s = heat.fluid,heat.result
    solid = mech.result
    mesh = solid.mesh
    ids = zeros(Int,mesh.dims)
    for (i,element) in enumerate(mesh.active_elements)
        ids[element] = i
    end
    speed(id) = sqrt(sum(((F.duct_face(mac,2a-1,id)+F.duct_face(mac,2a,id))/2)^2 for a in 1:3))
    shape,grad = F.Solid.q2_shape(0.,0.,0.,mesh.element_size_m)
    function local_u(i)
        dofs = F.Solid.element_dof_list(mesh,mesh.active_elements[i])
        return F.Solid.element_displacement_matrix(solid.displacement,dofs)
    end
    function equivalent(i)
        strain = F.Solid.strain_measure(local_u(i)'*grad,false)
        T = mech.temperature_terms_K[1,i]
        expansion = mech.plan["expansion_per_K"]*(T-mech.plan["thermal_reference_K"])
        stress = F.Solid.second_piola_stress(solid.material,strain-expansion*I)
        return F.Solid.von_mises_stress(stress)
    end
    fluid = (f.cell_id,f.origin_m,f.spacing_m)
    wall = (ids,mesh.origin,mesh.element_size_m)
    return [sample_plane(fluid...,"유체 속력","m/s",speed),
            sample_plane(fluid...,"유체 게이지압","Pa",i->mac.pressure_Pa[i]),
            sample_plane(fluid...,"유체 온도","K",i->f.temperature_K[i]),
            sample_plane(s.cell_id,s.origin_m,s.spacing_m,"고체 온도","K",i->s.temperature_K[i]),
            sample_plane(wall...,"동시 하중 변위 크기","m",i->norm(local_u(i)'*shape)),
            sample_plane(wall...,"동시 하중 등가응력","Pa",equivalent)]
end

const PALETTE = [(37,44,99),(38,91,151),(29,145,156),(88,187,145),(186,218,108),(255,221,91)]
function swatch(fraction)
    t = clamp(fraction,0.,1.)*(length(PALETTE)-1)
    index = min(floor(Int,t)+1,length(PALETTE)-1)
    rgb = round.(Int,PALETTE[index].+(t-index+1).*(PALETTE[index+1].-PALETTE[index]))
    return @sprintf("#%02x%02x%02x",rgb...)
end
escape_xml(s) = replace(s,"&"=>"&amp;","<"=>"&lt;",">"=>"&gt;")
short(x) = @sprintf("%.5g",x)
function panel(io,p,index)
    ox = 32+446*((index-1)%3)
    oy = 114+462*((index-1)÷3)
    nx,ny = size(p.values)
    step = min(324/nx,274/ny)
    left = 210-nx*step/2
    bottom = 218+ny*step/2
    lo,hi = extrema(filter(isfinite,vec(p.values)))
    println(io,"""<g transform="translate($ox $oy)">
    <rect width="430" height="446" rx="14" fill="#ffffff" stroke="#d5e1e6"/>
    <text x="24" y="34" font-size="20" font-weight="700">$(p.name)  [$(p.unit)]</text>
    <text x="24" y="58" font-size="14" fill="#466474">z = $(short(p.z)) m   ·   $nx × $ny</text>
    <g shape-rendering="crispEdges">""")
    for c in CartesianIndices(p.values)
        v = p.values[c]
        isfinite(v) || continue
        color = swatch(hi==lo ? .5 : (v-lo)/(hi-lo))
        x = left+(c[1]-1)*step
        y = bottom-c[2]*step
        println(io,"""<rect x="$x" y="$y" width="$step" height="$step" fill="$color"><title>$v $(p.unit)</title></rect>""")
    end
    println(io,"""</g>
    <path d="M $left $(bottom-ny*step) V $bottom H $(left+nx*step)" fill="none" stroke="#496576"/>
    <text x="210" y="377" text-anchor="middle" font-size="13">x  $(short(p.origin[1])) – $(short(p.origin[1]+nx*p.h)) m</text>
    <text transform="translate(31 218) rotate(-90)" text-anchor="middle" font-size="13">y  $(short(p.origin[2])) – $(short(p.origin[2]+ny*p.h)) m</text>
    <rect x="38" y="394" width="354" height="10" rx="5" fill="$(hi==lo ? swatch(.5) : "url(#scale)")"/>
    <text x="38" y="426" font-size="14">$(short(lo))</text>
    <text x="392" y="426" text-anchor="end" font-size="14">$(short(hi))</text>
    </g>""")
end

function save_sections(folder,title,results,pose)
    planes = section_data(results)
    open(joinpath(folder,"sections.csv"),"w") do io
        println(io,"field,unit,x_m,y_m,z_m,value,world_x_m,world_y_m,world_z_m")
        for p in planes,c in CartesianIndices(p.values)
            value = p.values[c]
            isfinite(value) || continue
            x,y = (p.origin[i]+(c[i]-0.5)*p.h for i in 1:2)
            println(io,join((p.name,p.unit,x,y,p.z,value,F.frame_world(pose,[x,y,p.z])...),","))
        end
    end
    open(joinpath(folder,"sections.svg"),"w") do io
        status = results["load"].checks["state"]=="observables_stable" ? "관측량 기준 통과" : "격자 수렴 미달"
        header = escape_xml(title)
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1386 1090" width="1386" height="1090">
        <title>Nuri 3D · $header</title>
        <defs><linearGradient id="scale">""")
        for t in range(0,1;length=length(PALETTE))
            println(io,"""<stop offset="$t" stop-color="$(swatch(t))"/>""")
        end
        println(io,"""</linearGradient></defs>
        <rect width="1386" height="1090" fill="#eff4f6"/>
        <g font-family="Malgun Gothic, Noto Sans CJK KR, sans-serif" fill="#122f40">
        <text x="34" y="42" font-size="17" fill="#126660" font-weight="700">NURI  /  3D   ·   지역 XY 단면  /  전역 위치는 CSV 참조</text>
        <text x="34" y="83" font-size="27" font-weight="700">$(escape_xml(first(title,35)))</text>
        <text x="1348" y="80" text-anchor="end" font-size="18">$status   ·   국부 피크 미인증</text>""")
        for (i,p) in enumerate(planes)
            panel(io,p,i)
        end
        println(io,"""<text x="34" y="1060" font-size="16" fill="#38576a">각 영역의 가운데에 가까운 셀·요소 중심 단면입니다. 색 범위는 그림별로 다릅니다. 흰색은 계산 영역 밖입니다.</text></g></svg>""")
    end
end
