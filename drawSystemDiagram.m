function drawSystemDiagram(P)
%DRAWSYSTEMDIAGRAM 绘制系统控制框图（不依赖 Simulink 渲染）

    if nargin < 1, P = CIA.params(); end

    f = figure('Color','w','Position',[60 60 1180 780]);
    axes('Position',[0 0 1 1]); hold on; axis off;
    xlim([0 1]); ylim([0 1]);

    colBody = [0.90 0.94 1.00];
    colCtl  = [1.00 0.93 0.85];
    colOpt  = [0.90 1.00 0.90];

    text(0.5, 0.972, '复合智能函数逼近控制系统', 'HorizontalAlignment','center', ...
         'FontName', P.font, 'FontSize', 17, 'FontWeight','bold');

    % ---------- 进化单元 ----------
    boxa(0.08, 0.905, 0.30, 0.055, ...
         '进化单元 GA（离线）：搜索 n_r, \sigma, w, G, \lambda', colOpt, P, 10);
    arrow(0.13, 0.905, 0.13, 0.862, true);
    text(0.245, 0.878, '结构参数同时作用于两个单元', 'FontName', P.font, ...
         'FontSize', 9, 'Color', [0.3 0.45 0.3]);

    % ---------- 逼近通道 ----------
    boxa(0.08, 0.780, 0.14, 0.075, sprintf('模糊单元\nSugeno 规则基'), colCtl, P, 10);
    boxa(0.08, 0.650, 0.14, 0.075, sprintf('神经单元\nKAN (B 样条)'), colCtl, P, 10);
    boxa(0.30, 0.780, 0.10, 0.075, 'ŷ_F', colBody, P, 12);
    boxa(0.30, 0.650, 0.10, 0.075, 'ŷ_K', colBody, P, 12);
    boxa(0.47, 0.715, 0.055, 0.075, 'Σ', colBody, P, 13);
    boxa(0.57, 0.715, 0.080, 0.075, 'ŷ', colBody, P, 12);
    boxa(0.745, 0.715, 0.105, 0.075, 'f(x_1,x_2)', colBody, P, 11);

    text(0.020, 0.905, 'x_1', 'FontName', P.font, 'FontSize', 12);
    text(0.020, 0.815, 'x_2', 'FontName', P.font, 'FontSize', 12);
    arrow(0.045, 0.900, 0.08, 0.845);
    arrow(0.045, 0.815, 0.08, 0.715);

    arrow(0.22, 0.8175, 0.30, 0.8175);
    arrow(0.22, 0.6875, 0.30, 0.6875);
    arrow(0.40, 0.8175, 0.485, 0.775);
    arrow(0.40, 0.6875, 0.485, 0.73);
    arrow(0.525, 0.7525, 0.57, 0.7525);

    c = [0.695 0.7525]; r = 0.016;
    rectangle('Position',[c(1)-r c(2)-r 2*r 2*r],'Curvature',1, ...
              'FaceColor','w','EdgeColor',[0.25 0.25 0.25],'LineWidth',1.1);
    text(c(1), c(2), '+', 'HorizontalAlignment','center','FontSize',10, ...
         'FontName',P.font);
    arrow(0.65, 0.7525, 0.679, 0.7525);
    arrow(0.745, 0.7525, 0.711, 0.7525);
    arrow(c(1), 0.7365, c(1), 0.705);
    text(0.700, 0.685, 'e = f − ŷ', 'FontName', P.font, 'FontSize', 10);

    text(0.30, 0.605, ['训练阶段：误差 e 作为教学信号回传（误差反馈学习）；' ...
         '测试阶段参数冻结'], 'FontName', P.font, 'FontSize', 9, ...
         'Color', [0.45 0.2 0.2]);
    text(0.57, 0.805, 'ŷ = ŷ_F + ŷ_K', 'FontName', P.font, 'FontSize', 9, ...
         'Color', [0.25 0.25 0.25]);

    % ---------- 闭环应用 ----------
    text(0.5, 0.535, '闭环跟踪应用：复合逼近器作前馈，PID 作反馈', ...
         'HorizontalAlignment','center', 'FontName', P.font, ...
         'FontSize', 14, 'FontWeight','bold');

    boxa(0.04, 0.38, 0.105, 0.08, 'r=f(x_1,x_2)', colBody, P, 10);
    boxa(0.215, 0.38, 0.05, 0.08, 'Σ', colBody, P, 12);
    boxa(0.335, 0.28, 0.135, 0.18, sprintf('控制器\n复合前馈 + PID'), colCtl, P, 10);
    boxa(0.545, 0.36, 0.070, 0.08, '饱和', colBody, P, 10);
    boxa(0.665, 0.36, 0.070, 0.08, '死区', colBody, P, 10);
    boxa(0.795, 0.34, 0.095, 0.12, sprintf('被控对象\nG(s)'), colBody, P, 10);

    arrow(0.145, 0.42, 0.215, 0.42);
    arrow(0.265, 0.42, 0.335, 0.42);
    arrow(0.47, 0.42, 0.545, 0.40);
    arrow(0.615, 0.40, 0.665, 0.40);
    arrow(0.735, 0.40, 0.795, 0.40);
    arrow(0.89, 0.40, 0.945, 0.40);
    text(0.955, 0.40, 'y', 'FontName', P.font, 'FontSize', 13);

    arrow(0.895, 0.34, 0.895, 0.19);
    arrow(0.895, 0.19, 0.24, 0.19);
    arrow(0.24, 0.19, 0.24, 0.38);
    text(0.56, 0.165, '反馈', 'FontName', P.font, 'FontSize', 10, ...
         'Color', [0.45 0.2 0.2]);

    boxa(0.78, 0.09, 0.11, 0.07, 'GA 参数整定', colOpt, P, 10);
    arrow(0.835, 0.16, 0.835, 0.34);
    text(0.60, 0.10, '\alpha, K_p, K_i, K_d', 'FontName', P.font, ...
         'FontSize', 10, 'Color', [0.3 0.45 0.3]);

    text(0.04, 0.055, ['分工：模糊单元逼近全局趋势（规则可解释）；' ...
         'KAN 逼近细节（样条可学习）；进化单元决定结构分配。'], ...
         'FontName', P.font, 'FontSize', 11);
    text(0.04, 0.025, ['闭环中：复合输出作前馈，PID 抑制对象动态与扰动，' ...
         'GA 整定前馈增益与 PID 参数。'], 'FontName', P.font, 'FontSize', 11);

    exportgraphics(f, fullfile(P.figdir,'fig_system.png'), 'Resolution', 200);
end

function boxa(x, y, w, h, txt, col, P, fs)
    if nargin < 8, fs = 11; end
    rectangle('Position',[x y w h], 'Curvature',0.08, 'LineWidth',1.2, ...
              'FaceColor',col, 'EdgeColor',[0.25 0.25 0.25]);
    text(x+w/2, y+h/2, txt, 'HorizontalAlignment','center', ...
         'VerticalAlignment','middle', 'FontName',P.font, 'FontSize',fs);
end

function arrow(x1, y1, x2, y2, dashed)
    if nargin < 5, dashed = false; end
    if dashed
        ls = '--';
    else
        ls = '-';
    end
    annotation('arrow', [x1 x2], [y1 y2], 'LineWidth', 1.1, ...
               'LineStyle', ls, 'HeadWidth', 7, 'HeadLength', 7);
end
