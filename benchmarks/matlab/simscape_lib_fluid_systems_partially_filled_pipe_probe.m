function simscape_lib_fluid_systems_partially_filled_pipe_probe(output_folder, names)
% 작업 501l (lib_fluid_systems): Partially Filled Pipe (IL)의 식을 밖에서 찾기 위한 탐침 기록이다.
% 사용: simscape_lib_fluid_systems_partially_filled_pipe_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_partially_filled_pipe_probe_*.csv
% 회로: 대기 저장조 n0. 압력 원천 두 개가 포트 A와 B의 게이지 압력을 강제하고, 신호 원천이 액위 AL을 강제한다.
%   (압력과 AL은 시각-값 표를 직선으로 잇는다.) 관의 내부 기록 (simlog)을 그대로 쓴다.
% 포트 (PC에서 확인): LConn [AL A], RConn [L B].
% 열: t [s], p_A, p_B [Pa], AL, 수위 [m], 질량 [kg], 부피 [m^3], mdot_A, mdot_B [kg/s], rho_A, rho_B [kg/m^3].
% 경우:
%   S1 잠김, 기본값. 압력 차를 층류-난류 전환 구간 (|Re| < 7000)에서 천천히 바꾼다.
%   S2 잠김, 다른 매개변수, 무른 액체 (beta 1e8, 밀도 정의 확인), 큰 압력 차.
%   S3 잠김, S2와 같은 관, 작은 압력 차 (전환 구간).
%   E1 드러남, 기본값, p_B 사인.  E2 드러남, 다른 매개변수, 무른 액체, 두 포트 압력이 함께 크게 변함.
%   O1 드러남, p_B가 꽉 찬 수위보다 크다 (넘침).  N1 드러남, p_B = p_A (빈 관, 수위 검사 끔).
%   N2, N3 거의 빈 관 (수위 하한, 음의 수위; N2는 다른 매개변수).  H1 시작 수위가 높이 차보다 크다.
%   Z0, Z1 AL = 0, AL = 1e-9 (잠김 판정).  R1 잠김 -> 드러남 -> 잠김 -> 드러남 (수위 검사 오류는 시작 뒤 경고다).
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    names = {'S1', 'S2', 'S3', 'E1', 'E2', 'O1', 'N1', 'N2', 'N3', 'H1', 'Z0', 'Z1', 'R1'};
end
for n = 1:numel(names)
    try
        record = run_case(probe_case(names{n}));
    catch failure
        fprintf('%s 실패: %s\n', names{n}, getReport(failure, 'extended', 'hyperlinks', 'off'));
        continue
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_partially_filled_pipe_probe_' names{n} '.csv']), 'w');
    fprintf(file_id, 't_s,p_A_Pa,p_B_Pa,AL_m,level_m,mass_kg,volume_m3,mdot_A_kg_s,mdot_B_kg_s,rho_A_kg_m3,rho_B_kg_m3\n');
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s: %d줄, 끝 시각 %g s\n', names{n}, size(record, 1), record(end, 1));
end
end

function c = probe_case(name)
default = {'length', 5, 'area', 0.01, 'Dh', 0.1128, 'elevation_drop', 5, 'g', 9.81, 'length_add', 1, ...
    'roughness', 15e-6, 'Re_lam', 2000, 'Re_tur', 4000, 'shape_factor', 64};
other = {'length', 7, 'area', 0.02, 'Dh', 0.1, 'elevation_drop', 3, 'g', 9, 'length_add', 2, ...
    'roughness', 5e-5, 'Re_lam', 1500, 'Re_tur', 5000, 'shape_factor', 60};
stiff = [870 1.5e9 2e-5];      % 밀도 [kg/m^3], 체적 탄성 계수 [Pa], 동점성 계수 [m^2/s]
soft = [870 1e8 2e-5];
t = linspace(0, 4, 401)';
c = struct('pipe', {default}, 'fluid', stiff, 'level', 5, 't', t, 'pa', 0 * t, 'pb', 0 * t, 'al', 0 * t + 1, 'check', 'error');
full_head = 870 * 9.81 * 5;
switch name
    case 'S1'
        c.pb = full_head + 1200 * (t / 2 - 1);
    case 'S2'
        c.pipe = other; c.fluid = soft; c.level = 3;
        c.pa = 3e6 + 2e6 * sin(pi * t / 2);
        c.pb = 3e6 + 2e6 * cos(pi * t / 2);
    case 'S3'
        c.pipe = other; c.fluid = soft; c.level = 3;
        c.pb = 870 * 9 * 3 + 3000 * (t / 2 - 1);
    case 'E1'
        c.level = 2.5; c.al = 0 * t - 1;
        c.pb = 30000 + 15000 * sin(pi * t);
    case 'E2'
        c.pipe = other; c.fluid = soft; c.level = 1.5; c.al = 0 * t - 1;
        c.pa = 3e6 + 2e6 * sin(pi * t);
        c.pb = c.pa + 14000 + 5000 * sin(2 * pi * t + 1);
    case 'O1'
        c.level = 4; c.al = 0 * t - 1;
        c.pb = 0 * t + 60000;
    case 'N1'
        c.level = 1; c.al = 0 * t - 1; c.check = 'none';
    case 'N2'
        c.pipe = other; c.fluid = soft; c.level = 0.2; c.al = 0 * t - 1; c.check = 'none';
        c.t = linspace(0, 0.4, 401)';
        c.pb = 100 * sin(5 * pi * c.t);
    case 'N3'
        c.level = 0.2; c.al = 0 * t - 1; c.check = 'none';
        c.t = linspace(0, 0.4, 401)';
        c.pb = -500 + 3000 * c.t;
    case 'H1'
        c.level = 6; c.al = 0 * t - 1;
        c.pb = 0 * t + 30000;
    case {'Z0', 'Z1'}
        c.al = 0 * t + 1e-9 * strcmp(name, 'Z1');
        c.pb = 0 * t + 30000;
    case 'R1'
        c.al = 1 - 2 * (mod(floor(t), 2) == 1);
        c.pb = 30000 + 15000 * sin(pi * t);
end
end

function record = run_case(c)
IL = 'fl_lib/Isothermal Liquid/';
num = @(value) num2str(value, 17);
model = 'lib_fluid_systems_partially_filled_pipe_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
at = @(name) [model '/' name];
add_block([IL 'Utilities/Isothermal Liquid Properties (IL)'], at('fluid'), 'rho_L_atm', num(c.fluid(1)), 'beta_L_atm', ...
    num(c.fluid(2)), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(c.fluid(3)), 'air_fraction', '0');
add_block([IL 'Elements/Reservoir (IL)'], at('tank'));
add_block([IL 'Sources/Pressure Source (IL)'], at('drive_a'));
add_block([IL 'Sources/Pressure Source (IL)'], at('drive_b'));
add_block('SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/Partially Filled Pipe (IL)', at('pipe'));
for k = 1:2:numel(c.pipe)
    set_param(at('pipe'), c.pipe{k}, num(c.pipe{k + 1}));
end
set_param(at('pipe'), 'level_init', num(c.level), 'level_check', ['simscape.enum.assert.action.' c.check]);
add_block('nesl_utility/Solver Configuration', at('solver'));
ports = @(name) get_param(at(name), 'PortHandles');
wire = @(from, to) add_line(model, from, to, 'autorouting', 'on');
fluid = ports('fluid'); tank = ports('tank'); drive_a = ports('drive_a'); drive_b = ports('drive_b');
pipe = ports('pipe'); solver = ports('solver');
wire(fluid.RConn(1), tank.LConn(1));
wire(solver.RConn(1), tank.LConn(1));
wire(drive_a.LConn(1), tank.LConn(1));
wire(drive_b.LConn(1), tank.LConn(1));
wire(drive_a.RConn(1), pipe.LConn(2));
wire(drive_b.RConn(1), pipe.RConn(2));
signals = {'pa', 'Pa', drive_a.LConn(2); 'pb', 'Pa', drive_b.LConn(2); 'al', 'm', pipe.LConn(1)};
workspace = get_param(model, 'ModelWorkspace');
for k = 1:3
    name = signals{k, 1};
    assignin(workspace, name, [c.t, c.(name)]);
    add_block('simulink/Sources/From Workspace', at(name), 'VariableName', name, 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', at([name '_ps']), 'Unit', signals{k, 2});
    source = ports(name); converter = ports([name '_ps']);
    wire(source.Outport(1), converter.Inport(1));
    wire(converter.RConn(1), signals{k, 3});
end
set_param(model, 'StopTime', num(c.t(end)), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(c.t, 17), 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', ...
    'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 300);
log = out.simlog.pipe;
value = @(node, unit) node.series.values(unit);
record = [log.mdot_A.series.time, value(log.A.p, 'Pa'), value(log.B.p, 'Pa'), value(log.AL, 'm'), value(log.level, 'm'), ...
    value(log.mass, 'kg'), value(log.volume, 'm^3'), value(log.mdot_A, 'kg/s'), value(log.mdot_B, 'kg/s'), ...
    value(log.rho_A, 'kg/m^3'), value(log.rho_B, 'kg/m^3')];
end
