function run_all()
%RUN_ALL 一键运行完整流程：数据 -> 训练 -> 评估 -> 闭环 -> Simulink -> 框图
%   运行后在 figs/、results/、models/ 生成全部结果与 final_control.slx。

    here = fileparts(mfilename('fullpath'));
    cd(here);
    addpath(here);

    P  = CIA.params();
    t0 = tic;

    fprintf('=== 1/6 生成数据集 ===\n');
    D = CIA.dataset(P);

    fprintf('=== 2/6 训练复合智能逼近系统 ===\n');
    M = trainSystem(P, D);

    fprintf('=== 3/6 逼近性能评估与出图 ===\n');
    evaluateSystem(P, D, M);

    fprintf('=== 4/6 闭环跟踪应用 ===\n');
    R = trackReference(P, M);

    fprintf('=== 5/6 Simulink 建模与一致性校验 ===\n');
    buildSimulinkModel(P);
    [ok, dev] = checkSimulink(P);

    fprintf('=== 6/6 系统控制框图 ===\n');
    drawSystemDiagram(P);

    fid = fopen(fullfile(P.resdir,'verification.txt'), 'w', 'n', 'UTF-8');
    fprintf(fid, '数值与一致性自检\n\n');
    fprintf(fid, 'KAN 梯度有限差分校验（最大相对误差）: %.3e\n', M.checks.grad);
    fprintf(fid, '手写 T-S 推理与 evalfis 最大差          : %.3e\n', M.checks.fis);
    fprintf(fid, 'Simulink vs MATLAB 逼近输出最大偏差    : %.3e\n', max(dev.f, dev.yhat));
    fprintf(fid, 'Simulink vs MATLAB 跟踪输出最大偏差    : %.3e\n', dev.y);
    fprintf(fid, '结论: %s\n', string(ok));
    fclose(fid);

    save(fullfile(P.resdir,'all.mat'), 'P', 'M', 'R', 'dev', 'ok');
    fprintf('\n全部完成，总用时 %.0f s\n', toc(t0));
end
