function M = trainSystem(P, D)
%TRAINSYSTEM 复合逼近系统的训练总装
%   模糊单元先逼近全局低频趋势，KAN 再拟合残差，GA 决定规则数与网络结构的分配。
%   同时训练消融对照：同结构 KAN 直接逼近、等参数量 MLP。

    fprintf('[0/5] 数值自检：KAN 梯度有限差分校验 ...\n');
    rng(P.seed);
    probe = CIA.kanCreate([2 4 1], 8, P.k);
    gradErr = CIA.kanGradCheck(probe, D.train.X(1:100,:), D.train.Y(1:100), 1e-5);
    fprintf('     梯度校验最大相对误差 = %.2e\n', gradErr);

    fprintf('[1/5] 进化控制单元：搜索结构与参数 ...\n');
    rng(P.seed);
    tG = tic;
    best = CIA.gaStructure(P, D);
    fprintf('     最优结构: nr=%d, sigma=%.2f, w=%d, G=%d, lambda=%.1e, fval=%.3e (%.1fs)\n', ...
            best.nr, best.sigma, best.w, best.G, best.lambda, best.fval, toc(tG));

    fprintf('[2/5] 模糊控制单元：拟合全局趋势 ...\n');
    fz = CIA.fuzzyFit(D.train.X, D.train.Y, best.nr, best.sigma);
    R  = D.train.Y - CIA.fuzzyEval(fz, D.train.X);

    fprintf('[3/5] 神经控制单元：KAN 拟合残差 ...\n');
    rng(P.seed + 5);
    net = CIA.kanCreate([2 best.w 1], best.G, P.k);
    valR = struct('X', D.val.X, 'Y', D.val.Y - CIA.fuzzyEval(fz, D.val.X));
    tK = tic;
    [net, hist] = CIA.kanTrain(net, D.train.X, R, ...
        struct('steps', P.steps, 'lr', P.lr, 'lambda', best.lambda, 'val', valR));
    fprintf('     KAN 残差训练完成 (%.1fs)\n', toc(tK));

    fprintf('[4/5] 消融对照：同结构 KAN 直接逼近 ...\n');
    rng(P.seed + 9);
    netA = CIA.kanCreate([2 best.w 1], best.G, P.k);
    [netA, histA] = CIA.kanTrain(netA, D.train.X, D.train.Y, ...
        struct('steps', P.steps, 'lr', P.lr, 'lambda', best.lambda, 'val', D.val));

    H = max(4, round(3*best.w*(best.G+5)/4));
    rng(11);
    [netM, histM] = CIA.mlpTrain(D.train.X, D.train.Y, H, ...
        struct('steps', P.steps, 'lr', P.lr, 'val', D.val));

    fprintf('[5/5] 指标评估与模型保存 ...\n');
    Yf = CIA.fuzzyEval(fz, D.test.X);
    Yk = CIA.kanForward(netA, D.test.X);
    Yc = Yf + CIA.kanForward(net, D.test.X);
    Ym = CIA.mlpForward(netM, D.test.X);

    M.best   = best;
    M.fz     = fz;
    M.net    = net;
    M.netA   = netA;
    M.netM   = netM;
    M.hist   = hist;
    M.histA  = histA;
    M.histM  = histM;
    M.H      = H;
    M.metrics.mlp      = CIA.metrics(Ym, D.test.Y);
    M.metrics.fuzzy    = CIA.metrics(Yf, D.test.Y);
    M.metrics.kan      = CIA.metrics(Yk, D.test.Y);
    M.metrics.composite= CIA.metrics(Yc, D.test.Y);
    M.nparams.kan      = 3*best.w*(best.G+5);
    M.nparams.fuzzy    = 3*best.nr^2;
    M.nparams.composite= M.nparams.kan + M.nparams.fuzzy;
    M.nparams.mlp      = 4*H + 1;
    M.Y.test = struct('fuzzy', Yf, 'kan', Yk, 'composite', Yc, 'mlp', Ym);
    M.checks.grad = gradErr;

    fis = CIA.fuzzyFis(fz);
    writeFIS(fis, fullfile(pwd, 'fuzzy_residual.fis'));
    fisErr = max(abs(evalfis(fis, D.test.X(1:300,:)) - CIA.fuzzyEval(fz, D.test.X(1:300,:))));
    fprintf('     T-S 手写推理与 evalfis 最大差 = %.2e\n', fisErr);
    M.checks.fis = fisErr;

    if ~exist(P.modeldir, 'dir'), mkdir(P.modeldir); end
    save(fullfile(P.modeldir, 'kan_model.mat'), 'net', 'netA', 'netM', ...
         'fz', 'best', 'hist', 'histA', 'histM', 'M', 'P', 'H');

    fprintf('     KAN 单独 RMSE=%.3e | 复合系统 RMSE=%.3e | MLP RMSE=%.3e\n', ...
            M.metrics.kan.rmse, M.metrics.composite.rmse, M.metrics.mlp.rmse);
end
