function R = trackReference(P, M)
%TRACKREFERENCE 闭环跟踪应用：复合逼近器作前馈，PID 作反馈
%   参考轨迹由目标函数沿参数路径生成；GA 分别整定"仅 PID"与"前馈+PID"两组参数，
%   对比 ITAE、稳态误差与控制量。

    Ts = P.track.Ts;
    T  = (0:Ts:P.track.Tend)';
    x1 = 0.8*sin(0.1*T);
    x2 = 0.8*sin(0.17*T + 0.4);
    r  = P.track.scale * CIA.target(x1, x2);
    X  = [x1 x2];
    Yhat = CIA.fuzzyEval(M.fz, X) + CIA.kanForward(M.net, X);

    sys  = tf(P.track.wn2, [1 P.track.w2zeta P.track.wn2]);
    sysd = c2d(sys, Ts, 'zoh');
    [A, B, C, D] = ssdata(sysd);

    opts = optimoptions('ga', 'Display', 'off', 'PopulationSize', 14, ...
                        'MaxGenerations', 8, 'FunctionTolerance', 1e-6);

    rng(P.seed + 100);
    fPid = @(p) itae(sim_loop(r, 0*Yhat, p, A,B,C,D,Ts,P), r, T, Ts);
    pPid = ga(fPid, 3, [],[],[],[], [0 0 0], [20 50 2], [], [], opts);

    rng(P.seed + 101);
    fFf = @(p) itae(sim_loop(r, Yhat, p, A,B,C,D,Ts,P), r, T, Ts);
    pFf = ga(fFf, 4, [],[],[],[], [0 0 0 0], [3 20 50 2], [], [], opts);

    [yPid, uPid] = sim_loop(r, 0*Yhat, pPid, A,B,C,D,Ts,P);
    [yFf,  uFf]  = sim_loop(r, Yhat,  pFf, A,B,C,D,Ts,P);

    R.T = T; R.r = r; R.Yhat = Yhat;
    R.yPid = yPid; R.yFf = yFf;
    R.uPid = uPid; R.uFf = uFf;
    R.pPid = pPid; R.pFf = pFf;
    R.metrics.pid = track_metrics(yPid, r, uPid, T, Ts);
    R.metrics.ff  = track_metrics(yFf,  r, uFf,  T, Ts);

    f9 = figure('Color','w','Position',[70 70 980 760]);
    tiledlayout(2,1,'Padding','compact','TileSpacing','compact');
    nexttile;
    plot(T, r, 'k--', 'LineWidth', 1.2); hold on;
    plot(T, yPid, 'LineWidth', 1.3);
    plot(T, yFf,  'LineWidth', 1.3);
    legend({'参考 r(t)=0.6f(x_1,x_2)','仅 PID 反馈','复合前馈 + PID'}, 'Location','best');
    xlabel('t / s'); ylabel('输出 y'); title('闭环跟踪响应');
    set(gca,'FontName',P.font,'FontSize',P.fs); grid on;
    nexttile;
    semilogy(T, abs(yPid - r) + 1e-12, 'LineWidth', 1.2); hold on;
    semilogy(T, abs(yFf - r) + 1e-12, 'LineWidth', 1.2);
    legend({'仅 PID','复合前馈 + PID'}, 'Location','best');
    xlabel('t / s'); ylabel('|误差|'); title('跟踪误差（对数坐标）');
    set(gca,'FontName',P.font,'FontSize',P.fs); grid on;
    exportgraphics(f9, fullfile(P.figdir,'fig_closed_loop.png'), 'Resolution', 200);

    save(fullfile(P.resdir,'tracking.mat'), 'R');
    fprintf('闭环：仅 PID ITAE=%.3f, RMSE=%.4f | 前馈+PID ITAE=%.3f, RMSE=%.4f\n', ...
            R.metrics.pid.itae, R.metrics.pid.rmse, R.metrics.ff.itae, R.metrics.ff.rmse);
end

function [y, u] = sim_loop(r, ff, p, A, B, C, D, Ts, P)
%SIM_LOOP 与 Simulink 离散状态空间一致的闭环递推（对象严格真，D=0）
    if numel(p) == 3
        alpha = 0; Kp = p(1); Ki = p(2); Kd = p(3);
    else
        alpha = p(1); Kp = p(2); Ki = p(3); Kd = p(4);
    end
    N = numel(r);
    y = zeros(N,1); u = zeros(N,1);
    xs = zeros(size(A,1),1);
    I = 0; ep = 0;
    for k = 1:N
        yk = C*xs;
        e = r(k) - yk;
        I = max(min(I + e*Ts, 20), -20);
        d = (e - ep)/Ts;
        uk = alpha*ff(k) + Kp*e + Ki*I + Kd*d;
        uk = max(min(uk, P.track.sat), -P.track.sat);
        if uk > P.track.dz
            uk = uk - P.track.dz;
        elseif uk < -P.track.dz
            uk = uk + P.track.dz;
        else
            uk = 0;
        end
        y(k) = yk; u(k) = uk; ep = e;
        xs = A*xs + B*uk;
    end
end

function J = itae(y, r, T, Ts)
    J = sum(T.*abs(r - y))*Ts;
end

function m = track_metrics(y, r, u, T, Ts)
    e = r - y;
    ss = T >= 1;
    m.itae    = sum(T.*abs(e))*Ts;
    m.rmse    = sqrt(mean(e.^2));
    m.rmse_ss = sqrt(mean(e(ss).^2));
    m.max     = max(abs(e));
    m.max_ss  = max(abs(e(ss)));
    m.energy  = sqrt(mean(u.^2));
end
