function simscape_battery_protection(folder)
% 전류와 온도에 임의의 계단을 주고 별도 폴더에 감지 신호를 기록한다.
% 각 행은 시각 [s], 전류 [A], 온도 [K], 과전류, 저온, 고온이다.
if isfile(folder) || isfolder(folder)
    error('결과를 담을 새 폴더가 필요합니다.')
end
mkdir(folder)
old = pwd;
restore = onCleanup(@() cd(old));
cd(folder)
dest = pwd;
scratch = tempname;
mkdir(scratch)
cd(scratch)
load_system('BatteryProtection')
curr = 'BatteryProtection/Battery Current Monitoring';
temp = 'BatteryProtection/Battery Temperature Monitoring';
% 정확히 한계에 닿는 입력, 반대 방향, 짧은 정상 복귀와 긴 이탈을 포함한다.
pattern=[0,1,1,1,1,1,0,0,0,-1,-1,-1,-1,-1,-1,0,0,0,...
        2,2,2,0,2,2,2,2,2,2,2,2,0,2,0,0,0,0,-2,-2,-2,-2,-2,-2,...
        -1,-1,-1,0,0,2,2,2,2,-2,-2,-2,-2,-2,0,0,0,0,0];
configs = [1 4 2; 1 1 1; 0.5 1.5 1; 1 2 0];
measure(dest,'bms_probe',pattern,configs,curr,temp)
% 검증용 파형을 새로 만들되 MATLAB 세션의 난수 상태를 바꾸지 않는다.
stream=RandStream('mt19937ar','Seed',3247);
pattern=[1 0 0 1 0 1 0 1 0 -1 0 -1 -1 -1 0 0 0 0 2 -2 -2 -2 -2 -2 -2 -2 0 0 0 ...
    repelem(randi(stream,[-2,2],1,60),randi(stream,[1,12],1,60))];
configs = [1 4 2; 1 3 7; 0.5 1.5 1; 1 2 0; 0.25 1.75 1.25; 1 8 3];
measure(dest,'bms_holdout',pattern,configs,curr,temp)
end

function measure(dest,label,pattern,configs,curr,temp)
time = (0:numel(pattern)-1)';
current = sign(pattern(:)).*(8+abs(pattern(:)));
temperature = 295+sign(pattern(:)).*(24+abs(pattern(:)));
for k = 1:size(configs,1)
    sample = configs(k,1);
    activation = configs(k,2);
    recovery = configs(k,3);
    y = probe(sample*time,current,temperature,curr,temp,sample,activation,recovery);
    assert(isequal(size(y),[numel(time),3]) && all(ismember(y(:),[0,1])))
    path = fullfile(dest,sprintf('%s%d.csv',label,k));
    writematrix([sample*time current temperature y],path)
    fprintf('%s %d, 경보 표본 수 %d %d %d\n',label,k,sum(y,1))
end
end

function y=probe(time,I,T,curr,temp,sample,qt,dt)
[~,model]=fileparts(tempname);
model=['bms_' model(1:min(end,15))];
assert(~bdIsLoaded(model))
new_system(model);
clean=onCleanup(@()close_system(model,0));
t=num2str(sample);
add_block(curr,[model '/C'],'ErrorLimit','0','QualTime',num2str(qt),'DisqualTime',num2str(dt),'Ts',t);
add_block(temp,[model '/T'],'MinMaxFlag','off','QualTimeUndertemp',num2str(qt),'DisqualTimeUndertemp',num2str(dt),...
 'QualTimeOvertemp',num2str(qt),'DisqualTimeOvertemp',num2str(dt),'Ts',t,'UndertemperatureLimit','270','OvertemperatureLimit','320');
add_block('simulink/Sources/From Workspace',[model '/Ic'],'VariableName','xCurrent','Interpolate','off','OutputAfterFinalValue','Holding final value','SampleTime',t);
add_block('simulink/Sources/From Workspace',[model '/Tc'],'VariableName','xTemp','Interpolate','off','OutputAfterFinalValue','Holding final value','SampleTime',t);
add_block('simulink/Sources/Constant',[model '/high'],'Value','9','SampleTime',t);
add_block('simulink/Sources/Constant',[model '/low'],'Value','-9','SampleTime',t);
add_line(model,'Ic/1','C/1');add_line(model,'high/1','C/2');add_line(model,'low/1','C/3');
add_line(model,'Tc/1','T/1');
src={'C/1','T/1','T/2'};
for i=1:numel(src)
    name=sprintf('out%d',i);
    add_block('simulink/Sinks/To Workspace',[model '/' name],'VariableName',name,'SaveFormat','Array');
    add_line(model,src{i},[name '/1']);
end
set_param(model,'Solver','FixedStepDiscrete','FixedStep',t,'StopTime',num2str(time(end)))
settings=Simulink.SimulationInput(model);
settings=settings.setVariable('xCurrent',[time,I]);
settings=settings.setVariable('xTemp',[time,T]);
result=sim(settings);
y=[double(result.out1),double(result.out2),double(result.out3)];
end
