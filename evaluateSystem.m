function evaluateSystem(P, D, M)
%EVALUATESYSTEM 逼近性能评估：生成图表与指标表
%   图 2–9：目标函数、训练曲线、逼近曲面、误差热图、边函数、模糊单元、GA 收敛、消融对比。

    if nargin < 3 || isempty(M)
        S = load(fullfile(P.modeldir, 'kan_model.mat'));
        M = S.M; P = S.P;
    end
    if nargin < 2 || isempty(D)
        D = CIA.dataset(P);
    end

    ng = P.n_test_grid;
    Xt = D.test.X;
    F  = reshape(D.test.Y, ng, ng);
    X1 = reshape(Xt(:,1), ng, ng);
    X2 = reshape(Xt(:,2), ng, ng);

    Yf = reshape(M.Y.test.fuzzy, ng, ng);
    Yk = reshape(M.Y.test.kan, ng, ng);
    Yc = reshape(M.Y.test.composite, ng, ng);

    style = @(h) set(h, 'FontName', P.font, 'FontSize', P.fs);

    % ---- 图 2：目标函数与采样点 ----
    f1 = figure('Color','w','Position',[80 80 900 640]);
    surf(X1, X2, F, 'EdgeColor','none'); hold on;
    plot3(D.train.X(:,1), D.train.X(:,2), D.train.Y + 2.2, 'k.', 'MarkerSize', 4);
    colormap parula; shading interp; view(-38, 42);
    xlabel('x_1'); ylabel('x_2'); zlabel('f(x_1,x_2)');
    title('复杂目标函数与训练采样点（黑点）');
    style(gca); grid on;
    exportgraphics(f1, fullfile(P.figdir,'fig_target.png'), 'Resolution', 200);

    % ---- 图 3：训练曲线 ----
    f2 = figure('Color','w','Position',[80 80 780 520]);
    semilogy(M.hist.steps, M.hist.train, 'LineWidth', 1.4); hold on;
    if any(isfinite(M.hist.val))
        semilogy(M.hist.steps, max(M.hist.val, 1e-8), 'LineWidth', 1.4);
        legend({'训练损失','验证 RMSE'}, 'Location','northeast');
    else
        legend({'训练损失'}, 'Location','northeast');
    end
    xlabel('迭代步数'); ylabel('MSE / RMSE');
    title('KAN 训练过程（拟合模糊单元残差）');
    style(gca); grid on;
    exportgraphics(f2, fullfile(P.figdir,'fig_kan_train.png'), 'Resolution', 200);

    % ---- 图 7：逼近曲面 2×2 ----
    f3 = figure('Color','w','Position',[60 60 1100 850]);
    tiledlayout(2,2,'Padding','compact','TileSpacing','compact');
    nexttile; surf(X1,X2,F,'EdgeColor','none'); shading interp; view(-38,42);
    title('真实函数 f'); xlabel('x_1'); ylabel('x_2'); style(gca);
    nexttile; surf(X1,X2,Yk,'EdgeColor','none'); shading interp; view(-38,42);
    title(sprintf('KAN 单独逼近 (RMSE=%.2e)', M.metrics.kan.rmse)); xlabel('x_1'); ylabel('x_2'); style(gca);
    nexttile; surf(X1,X2,Yc,'EdgeColor','none'); shading interp; view(-38,42);
    title(sprintf('复合系统 (RMSE=%.2e)', M.metrics.composite.rmse)); xlabel('x_1'); ylabel('x_2'); style(gca);
    nexttile; pcolor(X1,X2,abs(Yc-F)); shading interp;
    title('复合系统绝对误差分布'); xlabel('x_1'); ylabel('x_2'); colorbar; style(gca);
    exportgraphics(f3, fullfile(P.figdir,'fig_approx.png'), 'Resolution', 200);

    % ---- 图 8：误差热图对比 ----
    f4 = figure('Color','w','Position',[80 80 1000 420]);
    tiledlayout(1,2,'Padding','compact','TileSpacing','compact');
    nexttile; pcolor(X1,X2,abs(Yk-F)); shading interp; colorbar;
    title('KAN 单独：|误差|'); xlabel('x_1'); ylabel('x_2'); style(gca);
    nexttile; pcolor(X1,X2,abs(Yc-F)); shading interp; colorbar;
    title('复合系统：|误差|'); xlabel('x_1'); ylabel('x_2'); style(gca);
    exportgraphics(f4, fullfile(P.figdir,'fig_error_maps.png'), 'Resolution', 200);

    % ---- 图 4：学到的边函数 ----
    net = M.net;
    xg = linspace(-1,1,301)';
    nW = net.layers(1).out;
    f5 = figure('Color','w','Position',[40 40 max(1000, 120*nW + 200) 760]);
    tiledlayout(3, nW, 'Padding','compact', 'TileSpacing','compact');
    for i = 1:2
        L = net.layers(1);
        for j = 1:L.out
            nexttile;
            [B,~] = CIA.basis(xg, L.t, net.k);
            cij = reshape(L.C(i,j,:), [], 1);
            phi = L.Wb(i,j)*CIA.silu(xg) + L.Ws(i,j)*(B*cij);
            plot(xg, phi, 'LineWidth', 1.2);
            title(sprintf('\\phi^1_{%d,%d}', i, j), 'FontSize', 9);
            set(gca,'FontName',P.font,'FontSize',8,'XTick',[-1 0 1]);
            grid on;
            if i == 2, xlabel('x'); end
        end
    end
    L = net.layers(2);
    for j = 1:L.out
        nexttile;
        [B,~] = CIA.basis(xg, L.t, net.k);
        cij = reshape(L.C(1,j,:), [], 1);
        phi = L.Wb(1,j)*CIA.silu(xg) + L.Ws(1,j)*(B*cij);
        plot(xg, phi, 'LineWidth', 1.2);
        title(sprintf('\\phi^2_{%d}', j), 'FontSize', 9);
        set(gca,'FontName',P.font,'FontSize',8,'XTick',[-1 0 1]);
        grid on; xlabel('z');
    end
    sgtitle('KAN 学到的边函数（B 样条）', 'FontName', P.font);
    exportgraphics(f5, fullfile(P.figdir,'fig_edges.png'), 'Resolution', 200);

    % ---- 图 5：模糊单元 ----
    fz = M.fz;
    f6 = figure('Color','w','Position',[60 60 1050 420]);
    tiledlayout(1,2,'Padding','compact','TileSpacing','compact');
    nexttile; hold on;
    xmf = linspace(-1,1,301)';
    for i = 1:fz.nr
        plot(xmf, exp(-(xmf-fz.centers(i)).^2/(2*fz.sigma^2)), 'LineWidth', 1.3);
    end
    xlabel('x'); ylabel('\mu'); title(sprintf('高斯隶属函数 (n_r=%d, \\sigma=%.2f)', fz.nr, fz.sigma));
    style(gca); grid on; xlim([-1 1]);
    nexttile;
    Yfz = reshape(CIA.fuzzyEval(fz, Xt), ng, ng);
    surf(X1,X2,Yfz,'EdgeColor','none'); shading interp; view(-38,42);
    xlabel('x_1'); ylabel('x_2'); title('模糊单元输出：全局趋势'); style(gca);
    exportgraphics(f6, fullfile(P.figdir,'fig_fuzzy.png'), 'Resolution', 200);

    % ---- 图 6：GA 收敛 ----
    f7 = figure('Color','w','Position',[80 80 760 500]);
    plot(M.best.history, 'o-', 'LineWidth', 1.5, 'MarkerSize', 4);
    xlabel('适应度评估次数'); ylabel('最优适应度');
    title(sprintf('进化控制单元收敛过程（%d 次评估）', M.best.nEval));
    style(gca); grid on;
    exportgraphics(f7, fullfile(P.figdir,'fig_ga.png'), 'Resolution', 200);

    % ---- 图 9：消融对比 ----
    f8 = figure('Color','w','Position',[80 80 820 520]);
    vals = [M.metrics.mlp.rmse, M.metrics.fuzzy.rmse, M.metrics.kan.rmse, M.metrics.composite.rmse];
    b = bar(vals); set(gca,'YScale','log');
    set(b, 'FaceColor', [0.30 0.55 0.85]);
    xticklabels({sprintf('MLP\n(%d 参数)', M.nparams.mlp), ...
                 sprintf('仅模糊\n(%d 参数)', M.nparams.fuzzy), ...
                 sprintf('仅 KAN\n(%d 参数)', M.nparams.kan), ...
                 sprintf('复合系统\n(%d 参数)', M.nparams.composite)});
    ylabel('测试集 RMSE（对数）'); title('消融对比');
    grid on; style(gca);
    exportgraphics(f8, fullfile(P.figdir,'fig_ablation.png'), 'Resolution', 200);

    % ---- 指标表 ----
    names = {'MLP','仅模糊','仅KAN','复合系统'}';
    T = table(names, ...
        [M.metrics.mlp.rmse; M.metrics.fuzzy.rmse; M.metrics.kan.rmse; M.metrics.composite.rmse], ...
        [M.metrics.mlp.mae;  M.metrics.fuzzy.mae;  M.metrics.kan.mae;  M.metrics.composite.mae], ...
        [M.metrics.mlp.max;  M.metrics.fuzzy.max;  M.metrics.kan.max;  M.metrics.composite.max], ...
        'VariableNames', {'Model','RMSE','MAE','MaxError'});
    writetable(T, fullfile(P.resdir,'ablation.csv'));

    fid = fopen(fullfile(P.resdir,'metrics.txt'), 'w', 'n', 'UTF-8');
    fprintf(fid, '复合智能函数逼近系统 —— 测试集指标\n');
    fprintf(fid, '样本数 %d，目标函数定义域 [-1,1]^2\n\n', M.metrics.composite.n);
    fprintf(fid, '%-10s %12s %12s %12s %10s %10s\n', ...
            '模型','RMSE','MAE','最大误差','R^2','参数量');
    rows = {'MLP',M.metrics.mlp,M.nparams.mlp; ...
            '仅模糊',M.metrics.fuzzy,M.nparams.fuzzy; ...
            '仅 KAN',M.metrics.kan,M.nparams.kan; ...
            '复合系统',M.metrics.composite,M.nparams.composite};
    for k = 1:size(rows,1)
        m = rows{k,2};
        fprintf(fid, '%-10s %12.4e %12.4e %12.4e %10.6f %10d\n', ...
                rows{k,1}, m.rmse, m.mae, m.max, m.r2, rows{k,3});
    end
    fprintf(fid, '\nGA 最优结构: n_r=%d, sigma=%.3f, w=%d, G=%d, lambda=%.2e\n', ...
            M.best.nr, M.best.sigma, M.best.w, M.best.G, M.best.lambda);
    fclose(fid);

    fprintf('图表已输出到 figs/，指标表已输出到 results/\n');
end
