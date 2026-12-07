function buildSimulinkModel(P)
%BUILDSIMULINKMODEL 程序化生成 final_control.slx
%   逼近支路：正弦扫描 -> KAN 块 + 模糊逻辑控制器块 -> 复合输出（与真值对比、记录）
%   跟踪支路：参考 -> 控制器块（KAN+模糊+PID，权重内联）-> 饱和 -> 死区 ->
%             离散状态空间对象 -> 反馈
%   模型自包含：KAN 权重以数值字面量内联，FIS 由 PreLoadFcn 自动载入。

    if nargin < 1, P = CIA.params(); end
    S = load(fullfile(P.modeldir,'kan_model.mat'));
    net = S.net; fz = S.fz;
    T = load(fullfile(P.resdir,'tracking.mat'));
    p = T.R.pFf;

    prm.alpha = p(1); prm.Kp = p(2); prm.Ki = p(3); prm.Kd = p(4);
    prm.scale = P.track.scale;
    prm.Ts    = P.track.Ts;

    C = blockCode(net, fz, prm);

    sysd = c2d(tf(P.track.wn2, [1 P.track.w2zeta P.track.wn2]), P.track.Ts, 'zoh');
    [A, B, Cm, D] = ssdata(sysd);

    mdl = 'final_control';
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    new_system(mdl);

    % ---------------- 逼近支路 ----------------
    add_block('simulink/Sources/Sine Wave', [mdl '/Sine1'], ...
        'Amplitude','0.8','Frequency','0.1','Phase','0','SampleTime',num2str(P.track.Ts), ...
        'Position',[30 40 100 80]);
    add_block('simulink/Sources/Sine Wave', [mdl '/Sine2'], ...
        'Amplitude','0.8','Frequency','0.17','Phase','0.4','SampleTime',num2str(P.track.Ts), ...
        'Position',[30 160 100 200]);
    add_block('simulink/Signal Routing/Mux', [mdl '/MuxIn'], ...
        'Inputs','2','Position',[160 95 170 155]);

    addMF(mdl, 'KAN',  [220 30 380 110], C.kan);
    add_block(fuzzyBlockPath(), [mdl '/FLC'], 'Position', [220 140 380 220]);
    set_param([mdl '/FLC'], 'FIS', 'fis_residual');
    addMF(mdl, 'Ftrue', [220 260 380 340], C.ftrue);

    add_block('simulink/Math Operations/Sum', [mdl '/SumY'], ...
        'Inputs','++','IconShape','rectangular','Position',[430 70 460 130]);
    add_block('simulink/Signal Routing/Mux', [mdl '/MuxOut'], ...
        'Inputs','2','Position',[520 150 530 230]);
    add_block('simulink/Sinks/Scope', [mdl '/ScopeApprox'], ...
        'NumInputPorts','1','Position',[600 140 650 240]);
    add_block('simulink/Sinks/To Workspace', [mdl '/TWApprox'], ...
        'VariableName','approx_out','SaveFormat','Timeseries', ...
        'SampleTime','-1','Position',[520 280 620 320]);

    % ---------------- 跟踪支路 ----------------
    addMF(mdl, 'Ctrl', [220 430 380 540], C.ctrl);
    add_block('simulink/Discontinuities/Saturation', [mdl '/Sat'], ...
        'UpperLimit',num2str(P.track.sat),'LowerLimit',num2str(-P.track.sat), ...
        'Position',[430 465 470 505]);
    add_block('simulink/Discontinuities/Dead Zone', [mdl '/DZ'], ...
        'UpperValue',num2str(P.track.dz),'LowerValue',num2str(-P.track.dz), ...
        'Position',[510 465 550 505]);
    add_block('simulink/Discrete/Discrete State-Space', [mdl '/Plant'], ...
        'A', mat2str(A, 10), 'B', mat2str(B, 10), 'C', mat2str(Cm, 10), ...
        'D', mat2str(D, 10), 'InitialCondition', mat2str(zeros(size(A,1),1)), ...
        'SampleTime', num2str(P.track.Ts), 'Position',[600 450 720 530]);

    add_block('simulink/Sinks/Scope', [mdl '/ScopeTrack'], ...
        'NumInputPorts','2','Position',[790 390 840 490]);
    add_block('simulink/Sinks/To Workspace', [mdl '/TWTrack'], ...
        'VariableName','track_out','SaveFormat','Timeseries', ...
        'SampleTime','-1','Position',[600 620 700 660]);
    add_block('simulink/Sinks/To Workspace', [mdl '/TWU'], ...
        'VariableName','u_out','SaveFormat','Timeseries', ...
        'SampleTime','-1','Position',[430 600 530 640]);

    % ---------------- 连线 ----------------
    add_line(mdl, 'Sine1/1', 'MuxIn/1', 'autorouting', 'on');
    add_line(mdl, 'Sine2/1', 'MuxIn/2', 'autorouting', 'on');
    add_line(mdl, 'MuxIn/1', 'KAN/1', 'autorouting', 'on');
    add_line(mdl, 'MuxIn/1', 'FLC/1', 'autorouting', 'on');
    add_line(mdl, 'Sine1/1', 'Ftrue/1', 'autorouting', 'on');
    add_line(mdl, 'Sine2/1', 'Ftrue/2', 'autorouting', 'on');
    add_line(mdl, 'KAN/1', 'SumY/1', 'autorouting', 'on');
    add_line(mdl, 'FLC/1', 'SumY/2', 'autorouting', 'on');
    add_line(mdl, 'Ftrue/1', 'MuxOut/1', 'autorouting', 'on');
    add_line(mdl, 'SumY/1', 'MuxOut/2', 'autorouting', 'on');
    add_line(mdl, 'MuxOut/1', 'ScopeApprox/1', 'autorouting', 'on');
    add_line(mdl, 'MuxOut/1', 'TWApprox/1', 'autorouting', 'on');

    add_line(mdl, 'Sine1/1', 'Ctrl/1', 'autorouting', 'on');
    add_line(mdl, 'Sine2/1', 'Ctrl/2', 'autorouting', 'on');
    add_line(mdl, 'Ctrl/1', 'Sat/1', 'autorouting', 'on');
    add_line(mdl, 'Sat/1', 'DZ/1', 'autorouting', 'on');
    add_line(mdl, 'DZ/1', 'Plant/1', 'autorouting', 'on');
    add_line(mdl, 'DZ/1', 'TWU/1', 'autorouting', 'on');
    add_line(mdl, 'Plant/1', 'Ctrl/3', 'autorouting', 'on');
    add_line(mdl, 'Ctrl/2', 'ScopeTrack/1', 'autorouting', 'on');
    add_line(mdl, 'Plant/1', 'ScopeTrack/2', 'autorouting', 'on');
    add_line(mdl, 'Plant/1', 'TWTrack/1', 'autorouting', 'on');

    set_param(mdl, 'PreLoadFcn', "fis_residual = readfis('fuzzy_residual.fis');");
    set_param(mdl, 'StopTime', num2str(P.track.Tend), ...
                   'Solver', 'FixedStepDiscrete', ...
                   'FixedStep', num2str(P.track.Ts), ...
                   'SaveTime', 'on', 'SaveOutput', 'off');

    save_system(mdl, fullfile(pwd, 'final_control.slx'));
    fprintf('已生成 final_control.slx\n');
end

% ===================== 局部函数 =====================

function addMF(mdl, name, pos, code)
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/' name], ...
        'Position', pos);
    sf = sfroot;
    ch = sf.find('-isa','Stateflow.EMChart','Path',[mdl '/' name]);
    ch.Script = code;
end

function p = fuzzyBlockPath()
    load_system('fuzblock');
    blks = find_system('fuzblock','SearchDepth',1,'Type','Block');
    i = find(contains(blks,'Fuzzy Logic') & contains(blks,'Controller') & ...
             ~contains(blks,'Ruleviewer') & ~contains(blks,'PID'), 1);
    p = blks{i};
end

function C = blockCode(net, fz, prm)
%BLOCKCODE 由训练好的模型生成函数块源码（权重以数值字面量内联）
    w  = net.layers(1).out;
    k  = net.k;
    T  = net.layers(1).t;
    nB = net.layers(1).nB;

    Wb1 = net.layers(1).Wb;
    Ws1 = net.layers(1).Ws;
    Wb2 = net.layers(2).Wb;
    Ws2 = net.layers(2).Ws;

    C1 = zeros(2*w, nB);
    for i = 1:2
        for j = 1:w
            C1((i-1)*w+j, :) = reshape(net.layers(1).C(i,j,:), 1, []);
        end
    end
    C2 = zeros(w, nB);
    for j = 1:w
        C2(j, :) = reshape(net.layers(2).C(j,1,:), 1, []);
    end

    kanLines = {
        'function y = kan_approx(u)'
        '%#codegen'
        ['Wb1 = ' mat2str(Wb1, 10) ';']
        ['Ws1 = ' mat2str(Ws1, 10) ';']
        ['C1 = ' mat2str(C1, 10) ';']
        ['Wb2 = ' mat2str(Wb2, 10) ';']
        ['Ws2 = ' mat2str(Ws2, 10) ';']
        ['C2 = ' mat2str(C2, 10) ';']
        ['T = ' mat2str(T, 10) ';']
        sprintf('w = %d;', w)
        'a = [u(1); u(2)];'
        sprintf('B = bspl(a, T, %d);', k)
        'S = a./(1+exp(-a));'
        'z = zeros(w,1);'
        'for j = 1:w'
        '    for i = 1:2'
        '        z(j) = z(j) + Wb1(i,j)*S(i) + Ws1(i,j)*(C1((i-1)*w+j,:)*B(i,:)'');'
        '    end'
        'end'
        sprintf('B2 = bspl(z, T, %d);', k)
        'y = 0;'
        'for j = 1:w'
        '    y = y + Wb2(j)*silu(z(j)) + Ws2(j)*(C2(j,:)*B2(j,:)'');'
        'end'
        'end'
    };

    fLines = {
        'function y = f_true(x1, x2)'
        '%#codegen'
        'y = sin(3*pi*x1)*cos(2*pi*x2) + 0.5*exp(-4*(x1^2 + x2^2)) ...'
        '    + 0.3*x1*x2 + 0.2*sin(3*pi*(x1 + x2));'
        'end'
    };

    nr  = fz.nr;
    nR  = nr^2;
    a1  = fz.theta(1:nR);
    a2  = fz.theta(nR+1:2*nR);
    a0  = fz.theta(2*nR+1:3*nR);

    fzLines = {
        'function dy = fuzzy_resid(u)'
        '%#codegen'
        ['c = ' mat2str(fz.centers, 10) ';']
        sprintf('sig = %.10g;', fz.sigma)
        ['a1 = ' mat2str(a1, 10) ';']
        ['a2 = ' mat2str(a2, 10) ';']
        ['a0 = ' mat2str(a0, 10) ';']
        sprintf('nr = %d;', nr)
        'x1 = u(1); x2 = u(2);'
        'W = zeros(nr*nr,1);'
        's = 0;'
        'for i = 1:nr'
        '    m1 = exp(-(x1-c(i))^2/(2*sig^2));'
        '    for j = 1:nr'
        '        m2 = exp(-(x2-c(j))^2/(2*sig^2));'
        '        kk = (i-1)*nr + j;'
        '        W(kk) = m1*m2;'
        '        s = s + W(kk);'
        '    end'
        'end'
        'if s < 1e-12'
        '    s = 1;'
        'end'
        'dy = 0;'
        'for kk = 1:nr*nr'
        '    dy = dy + (W(kk)/s)*(a1(kk)*x1 + a2(kk)*x2 + a0(kk));'
        'end'
        'end'
    };

    ctrlLines = {
        'function [u, r] = ctrl(x1, x2, y)'
        '%#codegen'
        'persistent I ep'
        'if isempty(I)'
        '    I = 0;'
        '    ep = 0;'
        'end'
        sprintf('r = %.10g*f_true(x1, x2);', prm.scale)
        'e = r - y;'
        sprintf('I = I + e*%.10g;', prm.Ts)
        'if I > 20'
        '    I = 20;'
        'elseif I < -20'
        '    I = -20;'
        'end'
        sprintf('d = (e - ep)/%.10g;', prm.Ts)
        'yhat = kan_approx([x1; x2]) + fuzzy_resid([x1; x2]);'
        sprintf('u = %.10g*yhat + %.10g*e + %.10g*I + %.10g*d;', ...
                prm.alpha, prm.Kp, prm.Ki, prm.Kd)
        'ep = e;'
        'end'
    };

    bsplLines = {
        'function B = bspl(x, T, p)'
        '%#codegen'
        'nx = numel(x);'
        'm = numel(T);'
        'B = zeros(nx, m-1);'
        'for i = 1:m-1'
        '    if T(i+1) > T(i)'
        '        for kk = 1:nx'
        '            if x(kk) >= T(i) && x(kk) < T(i+1)'
        '                B(kk,i) = 1;'
        '            end'
        '        end'
        '        if T(i+1) == T(m)'
        '            for kk = 1:nx'
        '                if x(kk) == T(m)'
        '                    B(kk,i) = 1;'
        '                end'
        '            end'
        '        end'
        '    end'
        'end'
        'for d = 1:p'
        '    Bn = zeros(nx, m-1);'
        '    for i = 1:m-1-d'
        '        d1 = T(i+d) - T(i);'
        '        d2 = T(i+d+1) - T(i+1);'
        '        for kk = 1:nx'
        '            v = 0;'
        '            if d1 > 0'
        '                v = v + (x(kk)-T(i))/d1*B(kk,i);'
        '            end'
        '            if d2 > 0'
        '                v = v + (T(i+d+1)-x(kk))/d2*B(kk,i+1);'
        '            end'
        '            Bn(kk,i) = v;'
        '        end'
        '    end'
        '    B = Bn;'
        'end'
        sprintf('B = B(:, 1:%d);', nB)
        'end'
    };

    siluLines = {
        'function y = silu(x)'
        '%#codegen'
        'y = x/(1 + exp(-x));'
        'end'
    };

    C.kan   = strjoin([kanLines; bsplLines; siluLines], newline);
    C.ftrue = strjoin(fLines, newline);
    C.ctrl  = strjoin([ctrlLines; kanLines; fzLines; fLines; bsplLines; siluLines], newline);
end
