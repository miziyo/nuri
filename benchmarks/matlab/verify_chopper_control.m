function stats = verify_chopper_control()
% VERIFY_CHOPPER_CONTROL   별도 제품 예제 없이 표본 제어기와 전력 회로를 검산한다.
% MATLAB R2026a에서 addpath('benchmarks/matlab') 뒤 verify_chopper_control()을 실행한다.
% 운전 신호를 저장하지 않으며 이 함수에서 만든 모델만 닫는다.
stats.terminals = chopper_negative_terminal();
assert(max(abs(stats.terminals(:,2))) < 1e-9);
assert(max(abs(stats.terminals(:,3)-[7.8;4.2;7.8;3.6;3.6])) < 1e-6);
stats.pi = pi_reference_check();
stats.clock = measure_discrete_times();
assert(strcmpi(stats.clock.interpolation,'zoh'));
assert(numel(stats.clock.time)==11 && numel(stats.clock.all)==51);
assert(max(abs(stats.clock.raw-(0:10)'*0.005))<1e-12);
assert(max(abs(stats.clock.rawall-(0:50)'*0.001))<1e-12);
stats.pwm = pwm_clock_edges();
stats.rate = pwm_slow_fast();
% 주기 1 ms, 표본 50 μs에서 결정적인 속도 전환은 듀티비를 한 주기 늦춘다.
times = stats.rate(:,1);
steps = round(times/5e-5);
values = [0;0.99;0.55;0.2;0;1;0.75];
expected = values(1+floor(steps/20));
assert(max(abs(stats.rate(:,2)-expected))<1e-12);
assert(all(stats.rate(:,3)==double(expected>mod(steps,20)/19 | expected>=1)));
fprintf('PASS chopper, PI, signal logging, PWM and rate transition\n');
end

function records = chopper_negative_terminal()
% 2−를 1 V 전원에 10 Ω을 거쳐 잇고, 입력측 1−와의 전위차를 측정한다.
tools = simscape_record_tools();
device = 'ee_lib/Semiconductors & Converters/Converters/Average-Value Chopper';
records = zeros(5, 3);
for index = 1:5
    if index == 2
        % B형 초퍼의 역방향 전류를 만든다.
        load_blocks = {
            tools.dc_voltage('Regeneration', 'supply2', 16)
            tools.resistor('Load', 'out', 'supply2', 20)
            };
    else
        load_blocks = {tools.resistor('Load', 'out', 'return', 20)};
    end
    blocks = {
        {'Chopper', device, {'chopper_type', num2str(index)}, ...
            {'L1', 'duty', 'L2', 'feed', 'L3', 'ground', 'R1', 'out', 'R2', 'return'}}
        tools.constant_signal('Duty', 'duty', 0.65)
        tools.dc_voltage('Supply', 'feed', 12)
        tools.dc_voltage('Bias', 'bias', 1)
        tools.resistor('Shunt', 'bias', 'return', 10)
        tools.voltage_sensor('Negative', 'return', 'y1')
        tools.voltage_between('Terminal', 'out', 'return', 'y2')
        };
    blocks = [blocks; load_blocks];
    spec = struct('blocks', {blocks}, 'stop_s', 1e-3, 'steps', 4);
    [~, key] = fileparts(tempname);
    model = tools.model('chopper_', key, @(unused) spec, 1);
    cleanup = onCleanup(@() close_system(model, 0));
    set_param(model, 'MaxStep','1e-4');
    result = sim(model, 'TimeOut', 30);
    assert(size(result.yout,2)==2 && all(isfinite(result.yout(:))));
    records(index,:) = [index, result.yout(end,:)];
    clear cleanup;
end
disp(records)
end

function records = pi_reference_check()
% 합성 입력만으로 이산 제어기의 표본 순서와 출력 포화, 리셋 동작을 확인한다.
load_system('eeDiscretePi');
controllers = find_system('eeDiscretePi','SearchDepth',1,'Type','Block');
pi_block = controllers{contains(controllers,'Anti-Windup')};
ts = 0.01;
err = [0;1;2;1;0;-1;-1;0;5;5;5;1;0;0;-8;-8;-8;-1;0;0;1;1;0];
reset = zeros(size(err));
reset(10:11) = 1;
reset(18) = 1;
settings = {'Ts','0.01','Kp','0.2','Ki','17','A','-0.45','B','0.85','x0','0.06'};
records.err = err;
records.reset = reset;
records.pi = observed(pi_block,settings,[err,reset],ts);
records.nrst = observed(pi_block,settings,[err,reset*0],ts);
for testindex = 1:2
    previous = 0.06;
    predicted = zeros(size(err));
    for step = 1:numel(err)
        if testindex == 1 && reset(step) ~= 0
            previous = 0.06;
        end
        state = min(0.85,max(-0.45,previous + 17*ts*err(step)));
        predicted(step) = min(0.85,max(-0.45,0.2*err(step)+state));
        previous = state;
    end
    if testindex == 1
        measured = records.pi;
    else
        measured = records.nrst;
    end
    delta = max(abs(measured-predicted));
    fprintf('reset %d rows %d max error %.12g\n',testindex == 1,numel(measured),delta)
    assert(delta<=1e-12);
end
end

function info = measure_discrete_times()
% 같은 이산 신호를 두 가지 방식으로 기록해 시간축과 중간 표본을 비교한다.
[~, key] = fileparts(tempname);
model = matlab.lang.makeValidName(['n_steps_' key]);
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));
add_block('simulink/Sources/Clock',[model '/clock']);
add_block('simulink/Discrete/Zero-Order Hold',[model '/sample'],'SampleTime','0.001');
add_block('simulink/Sinks/Out1',[model '/read']);
add_line(model,'clock/1','sample/1');
add_line(model,'sample/1','read/1');
p = get_param([model '/sample'],'PortHandles');
set_param(p.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','clock1', ...
    'DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
stop_s = 0.05;
grid = (0:0.0025:stop_s)';
set_param(model,'StopTime',num2str(stop_s),'SolverType','Variable-step','Solver','daessc', ...
    'RelTol','1e-9','AbsTol','1e-9','SignalLogging','on','SignalLoggingName','log_signals', ...
    'SaveTime','on','TimeSaveName','time','LimitDataPoints','off','MaxStep','auto',...
    'OutputOption','SpecifiedOutputTimes','OutputTimes',mat2str(grid',17), ...
    'ReturnWorkspaceOutputs','on');
out = sim(model);
signal = out.log_signals.getElement('clock1');
info.time = signal.Values.Time;
info.raw = signal.Values.Data(:);
info.interpolation = signal.Values.DataInfo.Interpolation.Name;
fprintf('log %d, times %d, mode %s\n',numel(info.time),numel(out.time),info.interpolation);
disp([info.time(1:min(8,end)),info.raw(1:min(8,end))])
set_param(model,'OutputOption','RefineOutputTimes','Refine','1');
source = sim(model);
original = source.log_signals.getElement('clock1');
info.all = original.Values.Time;
info.rawall = original.Values.Data(:);
fprintf('full %d, times %d\n',numel(info.all),numel(source.time))
disp([info.all(1:7),info.rawall(1:7)])
end

function data = pwm_clock_edges()
% 상승 카운터 PWM의 경계, 듀티비가 도중에 바뀔 때의 적용 시각과 포화.
library = 'eePwmGenerator/PWM Generator';
data = {};
for n = [10 20 40 16]
    dt = 1e-3 / n;
    levels = [0 0.001 0.05 0.1 0.11 0.2499 0.25 0.251 0.29999 0.30 0.32 0.49 0.5 0.51 0.55 0.95 0.99 1];
    levels = [levels (0:n-1)/(n-1)];
    duty = [repelem(levels,n),mod((1:50*n)*0.031534, 1),0]';
    settings = {'Ts',num2str(dt,17),'Tper','0.001','Tdelay','0','CarrCount','Up'};
    recorded = observed(library,settings,duty,dt);
    indices = (0:numel(duty)-1)';
    ramp = mod(indices,n) / (n-1);
    direct = double(duty > ramp | duty >= 1);
    held = double(duty(1+floor(indices/n)*n) > ramp);
    fprintf('PWM %d  misses direct %d held %d\n',n,nnz(direct~=recorded),nnz(held~=recorded))
    fprintf('greater equal mismatch %d\n',nnz(double(duty >= ramp & duty > 0)~=recorded));
    failed = find(direct~=recorded);
    failed = failed(1:min(3,end));
    disp([indices(failed),duty(failed),ramp(failed),recorded(failed)])
    if n == 40
        % 표본이 40개면 듀티비와 반송파가 같을 때의 동작이 달라 현재 변환을 거부한다.
        assert(all(double(duty >= ramp & duty > 0)==recorded));
    else
        assert(all(direct==recorded));
    end
    data{end+1} = [indices,duty,recorded];
end
end

function signals = pwm_slow_fast()
% 느린 제어 주기의 듀티비를 무결성 옵션이 있는 빠른 캐리어로 넘긴다.
[~, key] = fileparts(tempname);
model = matlab.lang.makeValidName(['p_test_' key]);
load_system('eePwmGenerator');
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));
add_block('simulink/Sources/From Workspace',[model '/slow'], 'VariableName','dutyseries',...
    'SampleTime','0.001','Interpolate','off','OutputAfterFinalValue','Holding final value');
add_block('simulink/Signal Attributes/Rate Transition',[model '/rate'], ...
    'Integrity','on','Deterministic','on','InitialCondition','0','OutPortSampleTimeOpt','Specify',...
    'OutPortSampleTime','0.00005');
add_block('eePwmGenerator/PWM Generator',[model '/pwm'],'Ts','0.00005','Tper','0.001','Tdelay','0','CarrCount','Up');
add_block('simulink/Sinks/Out1',[model '/duty']);
add_block('simulink/Sinks/Out1',[model '/gate']);
add_line(model,'slow/1','rate/1');
add_line(model,'rate/1','pwm/1');
add_line(model,'rate/1','duty/1');
add_line(model,'pwm/1','gate/1');
set_param(model,'SolverType','Variable-step','Solver','daessc','StopTime','0.006',...
    'SaveOutput','on','OutputSaveName','yout','SaveFormat','Array','SaveTime','on','TimeSaveName','tout', ...
    'ReturnWorkspaceOutputs','on','LimitDataPoints','off');
input = Simulink.SimulationInput(model);
input = input.setVariable('dutyseries',[(0:6)'*1e-3,[0.99;0.55;0.2;0;1;0.75;0.1]]);
r = sim(input);
signals=[r.tout,r.yout];
disp(signals([true;any(diff(signals(:,2:3))~=0,2)],:))
end

function data = observed(library, settings, inputs, step_s)
[~, key] = fileparts(tempname);
model = matlab.lang.makeValidName(['m_ctrl_' key]);
load_system(strtok(library,'/'));
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));
add_block(library,[model '/Unit'],settings{:});
set_param(model, 'Solver','FixedStepDiscrete','FixedStep',num2str(step_s,17), ...
    'StopTime',num2str((size(inputs,1)-1)*step_s,17), 'OutputSaveName','yout', ...
    'SaveOutput','on','SaveFormat','Array','SaveTime','on','TimeSaveName','tout', ...
    'ReturnWorkspaceOutputs','on','LimitDataPoints','off');
t = (0:size(inputs,1)-1)'*step_s;
input = Simulink.SimulationInput(model);
for k=1:size(inputs,2)
    key=sprintf('u%d', k);
    add_block('simulink/Sources/From Workspace',[model '/' key], 'VariableName',key, ...
        'SampleTime',num2str(step_s,17),'Interpolate','off','OutputAfterFinalValue','Holding final value');
    add_line(model,[key '/1'],sprintf('Unit/%d',k));
    input = input.setVariable(key,[t,inputs(:, k)]);
end
add_block('simulink/Sinks/Out1',[model '/Result']);
add_line(model,'Unit/1','Result/1');
results = sim(input);
data = results.yout(:);
assert(numel(data)==numel(t)&&max(abs(results.tout-t))<1e-14&&all(isfinite(data)))
end
