function model = ab_pb_friction_stop_models(name)
% 작업 057c: AB/PB 마찰과 Hard Stop 시험 모델의 매개변수와 Simscape 블록 목록.
% 물리는 작업 030의 F1, F2, H1, H2, H3과 작업 031의 I1과 같다 (같은 기준해를 쓴다).
% 절점 0 = World (AB 또는 PB). 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍),
%   left (B 절점), right (F 또는 R 절점), input (입력 신호 번호 또는 0), outputs (센서 출력 번호 목록).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> S(t) = A sin(2π f t + φ) + b.
% 양쪽 경계 ±d는 한쪽 Hard Stop 두 개와 Spacer 두 개로 만든다:
%   Spacer (0 -> w_up, 길이 d), 위쪽 stop (B = 물체, F = w_up, 간격 d - x),
%   Spacer (w_lo -> 0, 길이 d), 아래쪽 stop (B = w_lo, F = 물체, 간격 x + d).
% 시작값은 모두 High 목표로 고정한다. 기록 시각 101개 (030, 031과 같다).
R = 'Rotational/Elements/';
RS = 'Rotational/Sources/';
RN = 'Rotational/Sensors/';
E = 'Translational/Elements/';
S = 'Translational/Sources/';
N = 'Translational/Sensors/';
high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
model.name = name;
model.n_out = 101;
pb_sensor = struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 1, 'input', 0, 'outputs', [1 2]);
ab_sensor = struct('lib', [RN 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 1, 'input', 0, 'outputs', [1 2]);
% Mass With Friction의 법선력은 N_ext + m g |cos β|이고 Properties가 없으면 g = 9.81, β = 0이다.
% F1의 정지 힘 25 N, 쿨롱 힘 20 N = 계수 (0.5, 0.4) × 법선력 50 N.
friction_pb = {'brkwy_coef', '0.5', 'Col_coef', '0.4', 'brkwy_vel', '0.1', 'visc_coef', '100'};
% F2의 정지 토크 0.05 N m, 쿨롱 토크 0.04 N m = 계수 (0.5, 0.4) × 반경 0.1 m × 법선력 1 N.
friction_ab = {'N_constant', '1', 'radius', '0.1', 'brkwy_coef', '0.5', 'Col_coef', '0.4', 'visc_coef', '0.001'};
switch name
    case {'F1', 'F1b', 'F1c'}
        model.world = 'PB';
        model.t_end = 4;
        model.inputs = [30 0 0.5 0];
        spring = struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', '20'}, high('length', 0), high('rest_length', 0)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', []);
        source = struct('lib', [S 'External Force Source (PB)'], 'params', {{}}, 'left', [], 'right', 1, 'input', 1, 'outputs', []);
        if strcmp(name, 'F1')
            body = {struct('lib', [E 'Mass With Friction (PB)'], 'params', {[{'mass', '1', 'N_constant', num2str(50 - 9.81, 17)}, friction_pb, high('v', 0)]}, 'left', 1, 'right', [], 'input', 0, 'outputs', [])};
        elseif strcmp(name, 'F1b')
            body = {struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', '1'}, high('v', 0)]}, 'left', 1, 'right', [], 'input', 0, 'outputs', [])
                struct('lib', [E 'Translational Friction (PB)'], 'params', {[{'N_constant', '50'}, friction_pb]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])};
        else
            body = {struct('lib', [E 'Mass With Length & Friction (PB)'], 'params', {[{'mass', '1', 'length', '0.05', 'N_constant', num2str(50 - 9.81, 17)}, friction_pb, high('v', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])};
        end
        model.blocks = [{pb_sensor}; body(:); {spring; source}];
    case {'F2', 'F2b'}
        model.world = 'AB';
        model.t_end = 4;
        model.inputs = [0.06 0 0.5 0];
        spring = struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', '0.05'}, high('theta_rel', 0), high('theta_rel_unloaded', 0)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', []);
        source = struct('lib', [RS 'External Torque Source (AB)'], 'params', {{}}, 'left', [], 'right', 1, 'input', 1, 'outputs', []);
        if strcmp(name, 'F2')
            body = {struct('lib', [R 'Inertia With Friction (AB)'], 'params', {[{'inertia', '0.01', 'brkwy_w', '0.1'}, friction_ab, high('w', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])};
        else
            body = {struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', '0.01'}, high('w', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
                struct('lib', [R 'Rotational Friction (AB)'], 'params', {[{'brkwy_w_rel', '0.1'}, friction_ab]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])};
        end
        model.blocks = [{ab_sensor}; body(:); {spring; source}];
    case {'H1', 'H3', 'I1'}
        model.world = 'PB';
        d = 0.1;
        if strcmp(name, 'H1')
            model.t_end = 1;
            model.inputs = zeros(0, 4);
            stop = [{'model', 'simscape.enum.hardstop.smooth', 'stiffness', '1e6', 'damping', '150', 'transition', '1e-4', 'transition_unit', 'm'}, high('gap_length', d)];
            others = {};
            v0 = 1;
        elseif strcmp(name, 'H3')
            model.t_end = 4;
            model.inputs = [15 0 0.5 0];
            stop = [{'model', 'simscape.enum.hardstop.fulldamped', 'stiffness', '1e4', 'damping', '50'}, high('gap_length', d)];
            others = {struct('lib', [E 'Translational Damper (PB)'], 'params', {{'damping', '1'}}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])
                struct('lib', [S 'External Force Source (PB)'], 'params', {{}}, 'left', [], 'right', 1, 'input', 1, 'outputs', [])};
            v0 = 0;
        else
            model.t_end = 6;
            model.inputs = [2 0 1/16 pi/2];
            stop = [{'model', 'simscape.enum.hardstop.modechart', 'coeff_rest', '0.7', 'v_tol', '0.001', 'f_tol', '0.001'}, high('gap_length', d)];
            others = {struct('lib', [S 'External Force Source (PB)'], 'params', {{}}, 'left', [], 'right', 1, 'input', 1, 'outputs', [])};
            v0 = 0;
        end
        walls = {struct('lib', [E 'Translational Spacer (PB)'], 'params', {high('length', d)}, 'left', 0, 'right', 'w_up', 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Hard Stop (PB)'], 'params', {stop}, 'left', 1, 'right', 'w_up', 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Spacer (PB)'], 'params', {high('length', d)}, 'left', 'w_lo', 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Hard Stop (PB)'], 'params', {stop}, 'left', 'w_lo', 'right', 1, 'input', 0, 'outputs', [])};
        mass = struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', '1'}, high('v', v0)]}, 'left', 1, 'right', [], 'input', 0, 'outputs', []);
        model.blocks = [{pb_sensor; mass}; walls; others(:)];
    case 'H2'
        model.world = 'AB';
        model.t_end = 2;
        model.inputs = [0.02 0 1 0];
        d = 0.1;
        stop = [{'model', 'simscape.enum.hardstop.fullundamped', 'stiffness', '100', 'damping', '0.01'}, high('theta_rel', d)];
        model.blocks = {ab_sensor
            struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', '0.01'}, high('w', 2)]}, 'left', 1, 'right', 'i2', 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Spacer (AB)'], 'params', {high('theta_rel', d)}, 'left', 0, 'right', 'w_up', 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Hard Stop (AB)'], 'params', {stop}, 'left', 1, 'right', 'w_up', 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Spacer (AB)'], 'params', {high('theta_rel', d)}, 'left', 'w_lo', 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Hard Stop (AB)'], 'params', {stop}, 'left', 'w_lo', 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [RS 'External Torque Source (AB)'], 'params', {{}}, 'left', [], 'right', 1, 'input', 1, 'outputs', [])};
    otherwise
        error('unknown model %s', name);
end
model.output_names = {'v', 'x'};
end
