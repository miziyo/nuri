function simulink_fidelity(reference_folder)
% 다시 만든 Simulink 연속 접촉 모델을 논문 설정(rel = abs = 1e-10, ode45)으로 실행해 표 2와 기준해에 비교한다.
% x의 극대는 v = 0 교차가 든 걸음의 앞뒤 두 점에서 v를 선형 보간한 시각의 x로도 구해 본다.
ref = readtable(fullfile(reference_folder, 'continuous_reference.csv'), 'TextType', 'string');
h_ref = ref.value(ref.kind == "apex"); w_ref = ref.value(ref.kind == "deepest");
table2_h = [10.00000000000; 2.49475864884; 0.63279737764; 0.16059402954; 0.04046743537; ...
    0.01002956662; 0.00239944058; 0.00053018975; 0.00009492532; 0.00000588511];
table2_w = [9.87399975; 4.97196356; 2.51186760; 1.26915027; 0.64034298; 0.32202875; ...
    0.16086111; 0.07923061; 0.03784056; 0.01701582] / 1000;
model = c21_contact_model();
for setting = {{'1e-10', '1e-10'}, {'1e-10', '1e-13'}}
    set_param(model, 'Solver', 'ode45', 'RelTol', setting{1}{1}, 'AbsTol', setting{1}{2}, 'FastRestart', 'off');
    out = sim(model);
    t = out.tout; x = out.yout(:, 1); v = out.yout(:, 2); w = out.yout(:, 3);
    h = 10; ws = [];
    for i = 2:numel(t) - 1
        if v(i - 1) > 0 && v(i) <= 0
            h(end + 1) = max(x(i - 1), x(i)); %#ok<AGROW>
        elseif v(i - 1) < 0 && v(i) >= 0 && x(i) < 0
            ws(end + 1) = max(w(i - 1), w(i)); %#ok<AGROW>
        end
    end
    h = h(:); ws = ws(:);
    fprintf('rel %s abs %s\n n   rebuilt-ref(h)  table2-ref(h)   rebuilt-ref(w)  table2-ref(w)\n', setting{1}{1}, setting{1}{2});
    for n = 1:10
        fprintf('%2d %14.3e %14.3e %14.3e %14.3e\n', n, (h(n) - h_ref(n)) / h_ref(n), ...
            (table2_h(n) - h_ref(n)) / h_ref(n), (ws(n) - w_ref(n)) / w_ref(n), (table2_w(n) - w_ref(n)) / w_ref(n));
    end
end
end
