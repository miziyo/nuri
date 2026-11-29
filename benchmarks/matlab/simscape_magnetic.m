function model = simscape_magnetic(output_folder, build_name)
% 작업 024: Simscape Foundation 자기 블록(릴럭턴스 힘 구동기 제외 12개)의 작은 모델을 풀어 CSV로 쓴다.
% 사용: simscape_magnetic()              -> benchmarks/data/simscape_magnetic_<이름>.csv
%       simscape_magnetic(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_magnetic([], 'K1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 자기 분야: 위치량 mmf [A], 흐름량 자속 phi [Wb]. 절점 이름 m1, m2, ...; mref = 자기 기준.
%   K1 코일: 직류 1 V - 저항 10 Ohm - 전류 센서 - 전자기 변환기 (Nw 100, p, n = 전기 기준).
%      자기: 변환기 N = m1, S = mref. m1 - 자속 센서 - m2 - 릴럭턴스 (g 1 mm, CSA 1e-4, mur 1) - m3
%      - 기본 릴럭턴스 2e6 - mref. MMF 센서는 릴럭턴스 양단 (N = m2, S = m3).
%   K2 영구 자석 (brAndMu: a 25 mm^2, l 0.02, muR 1.05, bR 1.2; N = m1, S = mref). m1 - 자속 센서 - m2
%      - 가변 릴럭턴스 (X = 1e-3 + 2e-3 t, Xmin 0, CSA 1e-4, mur 1) - m3 - 기본 릴럭턴스 1e6 - mref.
%      MMF 센서 1은 자석 양단 (N = m1, S = mref), MMF 센서 2는 기본 릴럭턴스 양단 (N = m3, S = mref).
%   K3 영구 자석 (brAndHc: a 25 mm^2, l 0.02, bR 1.2, hC 9e5; N = m1, S = mref). m1 - 자속 센서 - m2
%      - 제어 MMF 원천 (입력 100 + 200 t, N = m3, S = m2) - m3 - 기본 릴럭턴스 2e6 - mref.
%      MMF 센서 1은 자석 양단, MMF 센서 2는 기본 릴럭턴스 양단.
%   K4 절점 m1: MMF 원천 없음. 자속 원천 (PHI 5e-6, N = m1, S = mref), 제어 자속 원천 (입력 5e-6 t,
%      N = m1, S = mref), 영구 자석 (muAndHc: a 25 mm^2, l 0.02, muR 1.1, hC 8e5; N = m1, S = mref),
%      m1 - 자속 센서 - m2 - 기본 릴럭턴스 1e6 - mref. MMF 센서 1은 m1 (N = m1, S = mref).
%      MMF 원천 (mmf0 50, N = m5, S = mref) - 기본 릴럭턴스 1e6 - mref, MMF 센서 2는 m5의 원천 쪽 릴럭턴스 양단이 아니라
%      MMF 원천 양단과 같으므로 대신 자속 센서 2를 그 고리에 둔다.
% 출력: 열 1 = t [s], 열 2~4 = 아래 출력 1~3. 기록 시각 101개.
%   K1: 전류 [A], 자속 센서 [Wb], MMF 센서 [A]
%   K2, K3: 자속 센서, MMF 센서 1, MMF 센서 2
%   K4: 자속 센서, MMF 센서 1, 자속 센서 2
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12 (자속이 1e-5 Wb 크기다).

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'K1', 5e-4; 'K2', 1; 'K3', 1; 'K4', 1};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_magnetic_' name '.csv']), 'w');
    fprintf(file_id, 't_s,output1,output2,output3\n');
    fprintf(file_id, '%.17e,%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function connect_ports(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function model = new_model(name)
model = ['magnetic_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
add_block('fl_lib/Magnetic/Magnetic Elements/Magnetic Reference', [model '/MRef']);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
connect_ports(model, ports(model, 'Solver').RConn(1), ports(model, 'MRef').LConn(1));
for k = 1:3
    add_block('nesl_utility/PS-Simulink Converter', [model '/out' num2str(k) '_ps']);
    add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
    connect_ports(model, ports(model, ['out' num2str(k) '_ps']).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function port = mref(model)
port = ports(model, 'MRef').LConn(1);
end

% 두 단자 자기 소자와 원천: LConn(1) = N, RConn(1) = S (Simscape 기록으로 확인, 2026-11-29).
function [n_port, s_port] = add_two_port(model, path, name, parameters)
add_block(path, [model '/' name], parameters{:});
h = ports(model, name);
n_port = h.LConn(1);
s_port = h.RConn(1);
end

% 센서와 제어 원천: LConn(1) = N, RConn(1) = 신호, RConn(2) = S (가정; 모델 결과를 닫힌 해로 확인한다).
function [n_port, s_port, signal_port] = add_signal_two_port(model, path, name)
add_block(path, [model '/' name]);
h = ports(model, name);
n_port = h.LConn(1);
signal_port = h.RConn(1);
s_port = h.RConn(2);
end

function [n_port, s_port] = add_sensor(model, path, name, output_number)
[n_port, s_port, signal_port] = add_signal_two_port(model, path, name);
connect_ports(model, signal_port, ports(model, ['out' num2str(output_number) '_ps']).LConn(1));
end

function port = add_signal(model, name, initial_value, slope)
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps']);
if slope == 0
    add_block('simulink/Sources/Constant', [model '/' name], 'Value', num2str(initial_value, 17));
    connect_ports(model, ports(model, name).Outport(1), ports(model, [name '_ps']).Inport(1));
else
    add_block('simulink/Sources/Constant', [model '/' name '_slope'], 'Value', num2str(slope, 17));
    add_block('simulink/Continuous/Integrator', [model '/' name], 'InitialCondition', num2str(initial_value, 17));
    connect_ports(model, ports(model, [name '_slope']).Outport(1), ports(model, name).Inport(1));
    connect_ports(model, ports(model, name).Outport(1), ports(model, [name '_ps']).Inport(1));
end
port = ports(model, [name '_ps']).RConn(1);
end

function model = build_case(name)
E = 'fl_lib/Magnetic/Magnetic Elements/';
SEN = 'fl_lib/Magnetic/Magnetic Sensors/';
SRC = 'fl_lib/Magnetic/Magnetic Sources/';
model = new_model(name);
switch name
    case 'K1'
        add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/ERef']);
        eref = ports(model, 'ERef').LConn(1);
        add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', [model '/V'], 'v0', '1');
        add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R'], 'R', '10');
        add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', [model '/I']);
        add_block([E 'Electromagnetic Converter'], [model '/Coil'], 'Nw', '100');
        v = ports(model, 'V'); r = ports(model, 'R'); i = ports(model, 'I'); coil = ports(model, 'Coil');
        connect_ports(model, v.LConn(1), r.LConn(1));
        connect_ports(model, v.RConn(1), eref);
        connect_ports(model, r.RConn(1), i.LConn(1));
        connect_ports(model, i.RConn(2), coil.LConn(1));
        connect_ports(model, i.RConn(1), ports(model, 'out1_ps').LConn(1));
        connect_ports(model, coil.LConn(2), eref);
        [flux_n, flux_s] = add_sensor(model, [SEN 'Flux Sensor'], 'Flux', 2);
        connect_ports(model, coil.RConn(1), flux_n);
        connect_ports(model, coil.RConn(2), mref(model));
        [rel_n, rel_s] = add_two_port(model, [E 'Reluctance'], 'Gap', {'g', '1e-3', 'CSA', '1e-4', 'mur', '1'});
        connect_ports(model, flux_s, rel_n);
        [core_n, core_s] = add_two_port(model, [E 'Fundamental Reluctance'], 'Core', {'R', '2e6'});
        connect_ports(model, rel_s, core_n);
        connect_ports(model, core_s, mref(model));
        [mmf_n, mmf_s] = add_sensor(model, [SEN 'MMF Sensor'], 'MMF', 3);
        connect_ports(model, mmf_n, rel_n);
        connect_ports(model, mmf_s, rel_s);
    case {'K2', 'K3'}
        if strcmp(name, 'K2')
            magnet = {'a', '25', 'l', '0.02', 'remanent_field_parameters', ...
                'foundation.enum.remanent_field_params.brAndMu', 'muR', '1.05', 'bR', '1.2'};
        else
            magnet = {'a', '25', 'l', '0.02', 'remanent_field_parameters', ...
                'foundation.enum.remanent_field_params.brAndHc', 'bR', '1.2', 'hC', '9e5'};
        end
        [pm_n, pm_s] = add_two_port(model, [E 'Permanent Magnet'], 'PM', magnet);
        connect_ports(model, pm_s, mref(model));
        [flux_n, flux_s] = add_sensor(model, [SEN 'Flux Sensor'], 'Flux', 1);
        connect_ports(model, pm_n, flux_n);
        [mmf1_n, mmf1_s] = add_sensor(model, [SEN 'MMF Sensor'], 'MMF1', 2);
        connect_ports(model, mmf1_n, pm_n);
        connect_ports(model, mmf1_s, mref(model));
        [core_n, core_s] = add_two_port(model, [E 'Fundamental Reluctance'], 'Core', {'R', '2e6'});
        connect_ports(model, core_s, mref(model));
        if strcmp(name, 'K2')
            set_param([model '/Core'], 'R', '1e6');
            add_block([E 'Variable Reluctance'], [model '/VarRel'], 'Xmin', '0', 'CSA', '1e-4', 'mur', '1');
            h = ports(model, 'VarRel');
            connect_ports(model, h.LConn(1), flux_s);
            connect_ports(model, h.LConn(2), add_signal(model, 'X_in', 1e-3, 2e-3));
            connect_ports(model, h.RConn(1), core_n);
        else
            [src_n, src_s, signal] = add_signal_two_port(model, [SRC 'Controlled MMF Source'], 'Src');
            connect_ports(model, src_s, flux_s);
            connect_ports(model, src_n, core_n);
            connect_ports(model, signal, add_signal(model, 'mmf_in', 100, 200));
        end
        [mmf2_n, mmf2_s] = add_sensor(model, [SEN 'MMF Sensor'], 'MMF2', 3);
        connect_ports(model, mmf2_n, core_n);
        connect_ports(model, mmf2_s, mref(model));
    case 'K4'
        [fs_n, fs_s] = add_two_port(model, [SRC 'Flux Source'], 'FS', {'PHI', '5e-6'});
        connect_ports(model, fs_s, mref(model));
        [cfs_n, cfs_s, signal] = add_signal_two_port(model, [SRC 'Controlled Flux Source'], 'CFS');
        connect_ports(model, cfs_n, fs_n);
        connect_ports(model, cfs_s, mref(model));
        connect_ports(model, signal, add_signal(model, 'phi_in', 0, 5e-6));
        [pm_n, pm_s] = add_two_port(model, [E 'Permanent Magnet'], 'PM', {'a', '25', 'l', '0.02', ...
            'remanent_field_parameters', 'foundation.enum.remanent_field_params.muAndHc', 'muR', '1.1', 'hC', '8e5'});
        connect_ports(model, pm_n, fs_n);
        connect_ports(model, pm_s, mref(model));
        [flux_n, flux_s] = add_sensor(model, [SEN 'Flux Sensor'], 'Flux', 1);
        connect_ports(model, flux_n, fs_n);
        [core_n, core_s] = add_two_port(model, [E 'Fundamental Reluctance'], 'Core', {'R', '1e6'});
        connect_ports(model, flux_s, core_n);
        connect_ports(model, core_s, mref(model));
        [mmf_n, mmf_s] = add_sensor(model, [SEN 'MMF Sensor'], 'MMF1', 2);
        connect_ports(model, mmf_n, fs_n);
        connect_ports(model, mmf_s, mref(model));
        [src_n, src_s] = add_two_port(model, [SRC 'MMF Source'], 'MMFSrc', {'mmf0', '50'});
        connect_ports(model, src_s, mref(model));
        [flux2_n, flux2_s] = add_sensor(model, [SEN 'Flux Sensor'], 'Flux2', 3);
        connect_ports(model, src_n, flux2_n);
        [core2_n, core2_s] = add_two_port(model, [E 'Fundamental Reluctance'], 'Core2', {'R', '1e6'});
        connect_ports(model, flux2_s, core2_n);
        connect_ports(model, core2_s, mref(model));
    otherwise
        error('unknown magnetic case %s', name);
end
end
