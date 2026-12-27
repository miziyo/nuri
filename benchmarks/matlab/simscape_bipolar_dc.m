function simscape_bipolar_dc(target)
% 직류 바이어스에서 NPN과 PNP의 극성과 단자 저항 기여를 분리한다.
% 시트의 열은 극성, 아래의 입력 12개, Ib [A], Ic [A], Vbe [V], Vce [V]이다.
if nargin==0
    target=fullfile(pwd,'bipolar_dc.csv');
end
if isfile(target) || isfolder(target)
    error("대상 경로에 파일이나 디렉터리가 있습니다.")
end
tmp=tempname();
mkdir(tmp)
start=pwd;
restore=onCleanup(@() cd(start));
cd(tmp)
load_system('fl_lib')
load_system('ee_lib')
load_system('nesl_utility')
% hfe, RB·RC·RE [Ω], Vce [V], Ib [A]
basic=[100 .1 .1 .1 5 .001; 100 1 .01 .0001 5 .001; 100 .1 .1 .1 0 .001; ...
    80 2 .25 .05 2 .00025; 120 .01 .04 .2 4 .0005; 50 .5 .25 .05 .5 .003; ...
    100 .05 .05 0.001 3 .002; 100 0 0 0 5 .001; 100 1 .1 .09 0.3 .0001; ...
    200 1 .15 .3 2 .0005; 100 0 .5 .1 .7 .0005; 100 .1 .1 .5 5 .001];
basic=[basic repmat([50e-6 .001 5 .55 .0005 298.15],size(basic,1),1)];
% 첫 여섯 열에 hoe [S], Ic_h [A], Vce_h [V], V1 [V], I1 [A], Tmeas [K]를 더한다.
rows=[100 .1 25 .1 5 .0001 50e-6 .001 5 .55 .0005 298.15; ...
    100 .1 .1 2 4 .0001 50e-6 .001 5 .55 .0005 298.15; ...
    30 3 .01 .3 1 .0002 100e-6 .001 2 .50 .0002 298.15; ...
    20 .5 .1 .5 2 .0003 500e-6 .005 5 .60 .0005 298.15; ...
    30 .2 .02 4 3 .00025 1000e-6 .01 3 .58 .0005 298.15; ...
    120 2 .6 .1 .35 .0011 200e-6 .004 3 .57 .0004 298.15; ...
    100 1 .3 .1 -0.3 .0005 75e-6 .002 5 .55 .0004 298.15; ...
    180 1.2 1 .1 0 .0006 90e-6 .0015 4 .58 .0006 298.15; ...
    70 10 10 .5 5 .0007 180e-6 .004 4 .68 .0003 323.15; ...
    65 1.5 .3 1.5 5 .00008 90e-6 .0015 3.5 .63 .00075 288.15; ...
    100 .1 .1 .1 2 .001 50e-6 .001 5 .55 .0005 298.15; ...
    100 .1 .1 .1 3 .001 50e-6 .001 5 .55 .0005 298.15];
high=rows;
high(:,5)=6;
high(:,6)=0.0002;
low=high;
low(:,5)=2.5;
rows=[basic;rows;high;low];
values=nan(2*size(rows,1),5+size(rows,2));
for side=1:2
    signp = 3-2*side;
    if signp>0
        label='NPN'; cPort='R1'; ePort='R2';
    else
        label='PNP'; cPort='R2'; ePort='R1';
    end
    [~,name]=fileparts(tempname);
    mdl=['checkBJT' name(1:min(12,end))];
    assert(~bdIsLoaded(mdl))
    new_system(mdl);
    close=onCleanup(@()close_system(mdl,0));
    add_block('nesl_utility/Solver Configuration',[mdl '/Config']);
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference',[mdl '/GND']);
    for i=1:size(rows,1)
        qname=sprintf('q%d',i);
        iname=sprintf('i%d',i);
        vname=sprintf('v%d',i);
        tostr=@(x) num2str(x,17);
        add_block(['ee_lib/Semiconductors & Converters/' label ' Bipolar Transistor'],[mdl '/' qname],...
            'hfe',tostr(rows(i,1)),'RB',tostr(rows(i,2)),'RC',tostr(rows(i,3)),'RE',tostr(rows(i,4)),'C_BE','0','C_BC','0',...
            'hoe',tostr(rows(i,7)),'hoe_unit','1/Ohm','Ic_h',tostr(signp*rows(i,8)),'Ic_h_unit','A',...
            'Vce_h',tostr(signp*rows(i,9)),'Vce_h_unit','V','V1',tostr(signp*rows(i,10)),'V1_unit','V',...
            'I1',tostr(signp*rows(i,11)),'I1_unit','A','Tmeas',tostr(rows(i,12)),'Tmeas_unit','K');
        add_block('fl_lib/Electrical/Electrical Sources/DC Current Source',[mdl '/' iname],'i0',tostr(signp*rows(i,6)),'i0_unit','A');
        add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source',[mdl '/' vname],'v0',tostr(signp*rows(i,5)),'v0_unit','V');
        pconn(mdl,iname,'L1',qname,'L1');
        pconn(mdl,vname,'L1',qname,cPort);
        pconn(mdl,iname,'R1','GND','L1');
        pconn(mdl,vname,'R1','GND','L1');
        pconn(mdl,qname,ePort,'GND','L1');
    end
    pconn(mdl,'Config','R1','GND','L1');
    set_param(mdl,'StopTime','0.001','SimscapeLogType','all','Solver','daessc','RelTol','1e-10','AbsTol','1e-11')
    out=sim(mdl,'ReturnWorkspaceOutputs','on','TimeOut',120);
    assert(strcmp(char(string(out.SimulationMetadata.ExecutionInfo.StopEvent)),'ReachedStopTime'))
    for i=1:size(rows,1)
        q=out.simlog.(sprintf('q%d',i));
        ib=q.ib.series.values; ic=q.ic.series.values;
        vbe=q.vbe.series.values; vce=q.vce.series.values;
        values((side-1)*size(rows,1)+i,:)=[signp rows(i,:) ib(end) ic(end) vbe(end) vce(end)];
    end
    fprintf('%s %d rows\n',label,size(rows,1));
    clear close
end
assert(all(isfinite(values(:))))
cd(start)
assert(~isfile(target))
writematrix(values,target)
fprintf('계산 완료 %d행\n',size(values,1))
end
function pconn(mdl, a, pa, b, pb)
% 두 블록의 물리 포트를 잇는다. pa, pb는 'L1', 'R2' 같은 포트 이름이다.
ha = port_handle([mdl '/' a], pa);
hb = port_handle([mdl '/' b], pb);
add_line(mdl, ha, hb, 'autorouting', 'off');
end

function h = port_handle(blk, p)
ph = get_param(blk, 'PortHandles');
k = str2double(p(2:end));
if p(1) == 'L'
    h = ph.LConn(k);
else
    h = ph.RConn(k);
end
end
