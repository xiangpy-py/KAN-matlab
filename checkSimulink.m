function [ok, dev] = checkSimulink(P)
%CHECKSIMULINK 仿真 final_control.slx，并与 MATLAB 实现逐点比对
%   逼近支路与 KAN+模糊 的结果比对，跟踪支路与 trackReference 的结果比对；
%   任一偏差超过 1e-6 即报错。

    if nargin < 1, P = CIA.params(); end
    S = load(fullfile(P.modeldir,'kan_model.mat'));
    M = S.M; net = S.net;
    TR = load(fullfile(P.resdir,'tracking.mat'));
    R = TR.R;

    assignin('base', 'fis_residual', CIA.fuzzyFis(M.fz));

    mdl = 'final_control';
    if ~bdIsLoaded(mdl)
        load_system(mdl);
    end
    out = sim(mdl);

    ta = out.approx_out.Time;
    A  = out.approx_out.Data;
    x1 = 0.8*sin(0.1*ta);
    x2 = 0.8*sin(0.17*ta + 0.4);
    fM  = CIA.target(x1, x2);
    yhM = CIA.kanForward(net, [x1 x2]) + CIA.fuzzyEval(M.fz, [x1 x2]);
    eF = max(abs(A(:,1) - fM));
    eY = max(abs(A(:,2) - yhM));

    tt = out.track_out.Time;
    Y  = out.track_out.Data;
    if size(Y, 2) > 1
        ySim = Y(:,2);
    else
        ySim = Y;
    end
    eYr = max(abs(ySim - R.yFf));

    fprintf('逼近支路最大偏差: f=%.2e, yhat=%.2e\n', eF, eY);
    fprintf('跟踪支路最大偏差: y=%.2e\n', eYr);

    dev = struct('f', eF, 'yhat', eY, 'y', eYr);
    ok = eF < 1e-6 && eY < 1e-6 && eYr < 1e-6;
    if ~ok
        error('Simulink 与 MATLAB 实现不一致，请检查模型');
    end

    f = figure('Color','w','Position',[70 70 980 720]);
    tiledlayout(2,1,'Padding','compact','TileSpacing','compact');
    nexttile;
    plot(ta, fM, 'k--', 'LineWidth', 1.2); hold on;
    plot(ta, A(:,2), 'LineWidth', 1.2);
    legend({'真值 f','Simulink 复合输出'}, 'Location','best');
    xlabel('t / s'); ylabel('函数值'); title('Simulink 逼近支路');
    set(gca,'FontName',P.font,'FontSize',P.fs); grid on;
    nexttile;
    plot(tt, R.r, 'k--', 'LineWidth', 1.2); hold on;
    plot(tt, ySim, 'LineWidth', 1.2);
    legend({'参考 r','Simulink 输出 y'}, 'Location','best');
    xlabel('t / s'); ylabel('输出'); title('Simulink 跟踪支路');
    set(gca,'FontName',P.font,'FontSize',P.fs); grid on;
    exportgraphics(f, fullfile(P.figdir,'fig_simulink.png'), 'Resolution', 200);

    try
        print(['-s' mdl], '-dpng', '-r150', fullfile(P.figdir,'fig_simulink_model.png'));
    catch
        warning('模型截图失败（不影响仿真结果）');
    end
end
