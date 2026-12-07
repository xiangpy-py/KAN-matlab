classdef CIA
%CIA 复合智能逼近系统的核心库
%   集中管理参数、目标函数、数据集、KAN、MLP、Sugeno 模糊单元、进化搜索与指标。
%   全部为静态方法，供 trainSystem / evaluateSystem / trackReference 等调用。

    methods (Static)

        function P = params()
        %PARAMS 全流程参数、随机种子与路径
            P.seed          = 2026;
            P.domain        = [-1 1];
            P.train_range   = 1.0;
            P.n_train_grid  = 31;
            P.n_train_rand  = 200;
            P.n_val_grid    = 13;
            P.n_test_grid   = 81;

            P.k             = 3;
            P.G             = 12;
            P.lambda        = 1e-5;
            P.steps         = 3000;
            P.lr            = 2e-2;
            P.width         = 8;

            P.ga.pop        = 6;
            P.ga.gens       = 5;
            P.ga.steps      = 500;
            P.ga.lambda_log = [-7 -3];
            P.ga.G_opts     = [8 12 20];
            P.ga.w_opts     = [4 8 12];
            P.ga.nr_opts    = [5 7 9];
            P.ga.sigma      = [0.2 0.6];

            P.track.Ts      = 0.01;
            P.track.Tend    = 20;
            P.track.scale   = 0.6;
            P.track.sat     = 10;
            P.track.dz      = 0.05;
            P.track.wn2     = 25;
            P.track.zeta    = 0.7;
            P.track.w2zeta  = 2*P.track.zeta*sqrt(P.track.wn2);

            P.fs            = 12;
            P.font          = 'Microsoft YaHei';
            P.figdir        = fullfile(pwd,'figs');
            P.resdir        = fullfile(pwd,'results');
            P.modeldir      = fullfile(pwd,'models');
        end

        function y = target(x, z)
        %TARGET 待逼近的复杂函数（多尺度、不可分离，定义域 [-1,1]^2）
            y = sin(3*pi*x).*cos(2*pi*z) ...
                + 0.5*exp(-4*(x.^2 + z.^2)) ...
                + 0.3*x.*z ...
                + 0.2*sin(3*pi*(x+z));
        end

        function D = dataset(P)
        %DATASET 训练/验证/测试采样
            rng(P.seed);

            g = linspace(-P.train_range, P.train_range, P.n_train_grid);
            [X1, X2] = meshgrid(g, g);
            Xg = [X1(:) X2(:)];
            Xr = -P.train_range + 2*P.train_range*rand(P.n_train_rand, 2);
            X  = [Xg; Xr];

            D.train.X = X;
            D.train.Y = CIA.target(X(:,1), X(:,2));

            gv = linspace(-P.train_range, P.train_range, P.n_val_grid);
            [V1, V2] = meshgrid(gv, gv);
            D.val.X = [V1(:) V2(:)];
            D.val.Y = CIA.target(D.val.X(:,1), D.val.X(:,2));

            gt = linspace(P.domain(1), P.domain(2), P.n_test_grid);
            [T1, T2] = meshgrid(gt, gt);
            D.test.X = [T1(:) T2(:)];
            D.test.Y = CIA.target(D.test.X(:,1), D.test.X(:,2));
            D.test.extrap = max(abs(D.test.X), [], 2) > P.train_range + 1e-9;

            D.grid = g;
            D.grid_test = gt;
        end

        function m = metrics(Y, Ytrue)
        %METRICS 逼近误差指标
            e = Y - Ytrue;
            m.rmse = sqrt(mean(e.^2));
            m.mae  = mean(abs(e));
            m.max  = max(abs(e));
            m.r2   = 1 - sum(e.^2)/sum((Ytrue - mean(Ytrue)).^2);
            m.n    = numel(e);
        end

        % ---------------- KAN ----------------

        function t = knots(G, p)
        %KNOTS 均匀钳制节点向量（定义域 [-1,1]），首尾各重复 p+1 次
            edges = linspace(-1, 1, G+1);
            t = [-ones(1,p+1), edges(2:end-1), ones(1,p+1)];
        end

        function [B, dB] = basis(x, knots, p)
        %BASIS 均匀 B 样条基函数及其导数（Cox–de Boor 递推）
            x = x(:);
            knots = knots(:)';
            m = numel(knots);
            n = m - p - 1;

            B = CIA.basisRec(x, knots, p);

            if nargout > 1
                Bm = CIA.basisRec(x, knots, p-1);
                dB = zeros(numel(x), n);
                for i = 1:n
                    d1 = knots(i+p) - knots(i);
                    d2 = knots(i+p+1) - knots(i+1);
                    if d1 > 0
                        dB(:,i) = dB(:,i) + p/d1 * Bm(:,i);
                    end
                    if d2 > 0
                        dB(:,i) = dB(:,i) - p/d2 * Bm(:,i+1);
                    end
                end
            end
        end

        function net = kanCreate(widths, G, p)
        %KANCREATE 构造 KAN：每条边 φ(x)=w_b·silu(x)+w_s·Σc_i·B_i(x)
            net.k = p;
            net.widths = widths;
            net.G = G;
            net.layers = struct([]);

            for l = 1:numel(widths)-1
                ni = widths(l);
                no = widths(l+1);
                t  = CIA.knots(G, p);

                L.in  = ni;
                L.out = no;
                L.t   = t;
                L.nB  = numel(t) - p - 1;
                L.Wb  = 0.1*randn(ni, no);
                L.Ws  = ones(ni, no);
                L.C   = 0.1*randn(ni, no, L.nB)/sqrt(L.nB);

                net.layers = [net.layers, L];
            end
        end

        function [Y, cache] = kanForward(net, X)
        %KANFORWARD KAN 前向计算
            A = X;
            nL = numel(net.layers);
            cache = cell(nL, 1);

            for l = 1:nL
                L = net.layers(l);
                N = size(A, 1);

                B  = cell(L.in, 1);
                dB = cell(L.in, 1);
                S  = cell(L.in, 1);
                for i = 1:L.in
                    [B{i}, dB{i}] = CIA.basis(A(:,i), L.t, net.k);
                    S{i} = CIA.silu(A(:,i));
                end

                Z   = zeros(N, L.out);
                PHI = zeros(N, L.in, L.out);

                for i = 1:L.in
                    for j = 1:L.out
                        cij = reshape(L.C(i,j,:), [], 1);
                        phi = L.Wb(i,j)*S{i} + L.Ws(i,j)*(B{i}*cij);
                        PHI(:,i,j) = phi;
                        Z(:,j) = Z(:,j) + phi;
                    end
                end

                cache{l} = struct('A', A, 'B', {B}, 'dB', {dB}, 'S', {S}, 'PHI', PHI);
                A = Z;
            end

            Y = A;
        end

        function [loss, g, Y] = kanLossGrad(net, X, Yt, lambda)
        %KANLOSSGRAD 损失（MSE + 系数 L1）及其解析梯度
            if nargin < 4, lambda = 0; end

            [Y, cache] = CIA.kanForward(net, X);
            N = size(X, 1);
            R = Y - Yt;
            loss = mean(R.^2);
            dZ = 2*R/N;

            g = net;
            nL = numel(net.layers);

            for l = nL:-1:1
                L  = net.layers(l);
                Cc = cache{l};
                dWb = zeros(L.in, L.out);
                dWs = zeros(L.in, L.out);
                dC  = zeros(L.in, L.out, L.nB);
                dA  = zeros(N, L.in);

                for i = 1:L.in
                    for j = 1:L.out
                        dphi = dZ(:, j);
                        cij  = reshape(L.C(i,j,:), [], 1);
                        dC(i,j,:) = reshape(L.Ws(i,j)*(Cc.B{i}'*dphi), 1, 1, []);
                        dWb(i,j)  = sum(dphi .* Cc.S{i});
                        dWs(i,j)  = sum(dphi .* (Cc.B{i}*cij));
                        dA(:, i)  = dA(:, i) + dphi .* (L.Wb(i,j)*CIA.dsilu(Cc.A(:,i)) ...
                                    + L.Ws(i,j)*(Cc.dB{i}*cij));
                    end
                end

                g.layers(l).Wb = dWb;
                g.layers(l).Ws = dWs;
                g.layers(l).C  = dC;
                dZ = dA;
            end

            if lambda > 0
                nCoef = 0;
                for l = 1:nL
                    nCoef = nCoef + numel(net.layers(l).C);
                end
                for l = 1:nL
                    g.layers(l).C = g.layers(l).C + lambda*sign(net.layers(l).C)/nCoef;
                    loss = loss + lambda*sum(abs(net.layers(l).C(:)))/nCoef;
                end
            end
        end

        function [net, hist] = kanTrain(net, X, Y, opt)
        %KANTRAIN Adam 训练 KAN（每 1/4 步数学习率减半）
            if nargin < 4, opt = struct(); end
            steps = 2000; lr0 = 1e-2; lambda = 0; val = [];
            if isfield(opt,'steps'),  steps  = opt.steps;  end
            if isfield(opt,'lr'),     lr0    = opt.lr;     end
            if isfield(opt,'lambda'), lambda = opt.lambda; end
            if isfield(opt,'val'),    val    = opt.val;    end

            m = net;
            v = net;
            for l = 1:numel(net.layers)
                m.layers(l).Wb = zeros(size(net.layers(l).Wb));
                m.layers(l).Ws = zeros(size(net.layers(l).Ws));
                m.layers(l).C  = zeros(size(net.layers(l).C));
                v.layers(l) = m.layers(l);
            end

            hist.steps = 1;
            hist.train = 0;
            hist.val   = 0;
            log_every  = max(1, round(steps/50));

            t = 0;
            for it = 1:steps
                [loss, g] = CIA.kanLossGrad(net, X, Y, lambda);
                t = t + 1;
                lr = lr0 * 0.5^floor((it-1)/(steps/4));

                b1 = 0.9; b2 = 0.999; epsA = 1e-8;
                for l = 1:numel(net.layers)
                    for f = {'Wb', 'Ws', 'C'}
                        fld = f{1};
                        m.layers(l).(fld) = b1*m.layers(l).(fld) + (1-b1)*g.layers(l).(fld);
                        v.layers(l).(fld) = b2*v.layers(l).(fld) + (1-b2)*g.layers(l).(fld).^2;
                        mh = m.layers(l).(fld)/(1-b1^t);
                        vh = v.layers(l).(fld)/(1-b2^t);
                        net.layers(l).(fld) = net.layers(l).(fld) - lr*mh./(sqrt(vh)+epsA);
                    end
                end

                if it == 1 || mod(it, log_every) == 0 || it == steps
                    hist.steps(end+1) = it;
                    hist.train(end+1) = loss;
                    if ~isempty(val)
                        hist.val(end+1) = sqrt(mean((CIA.kanForward(net, val.X) - val.Y).^2));
                    else
                        hist.val(end+1) = NaN;
                    end
                end
            end
        end

        function [err, detail] = kanGradCheck(net, X, Y, lambda, ncheck)
        %KANGRADCHECK 中心差分校验解析梯度，最大相对误差 > 1e-6 时报错
            if nargin < 4, lambda = 0; end
            if nargin < 5, ncheck = 6; end

            rng(7);
            [~, g] = CIA.kanLossGrad(net, X, Y, lambda);

            h = 1e-6;
            rel = zeros(ncheck, 1);
            detail = zeros(ncheck, 2);

            for k = 1:ncheck
                l  = randi(numel(net.layers));
                L  = net.layers(l);
                i  = randi(L.in);
                j  = randi(L.out);
                which = randi(3);

                switch which
                    case 1
                        fld = 'Wb'; mIdx = 1; p0 = L.Wb(i,j);
                        ga_ = g.layers(l).Wb(i,j);
                    case 2
                        fld = 'Ws'; mIdx = 1; p0 = L.Ws(i,j);
                        ga_ = g.layers(l).Ws(i,j);
                    otherwise
                        fld = 'C';  mIdx = randi(L.nB); p0 = L.C(i,j,mIdx);
                        ga_ = g.layers(l).C(i,j,mIdx);
                end

                Lp = CIA.kanLossGrad(CIA.perturb(net,l,fld,i,j,mIdx,p0, h), X, Y, lambda);
                Lm = CIA.kanLossGrad(CIA.perturb(net,l,fld,i,j,mIdx,p0,-h), X, Y, lambda);
                num = (Lp - Lm)/(2*h);
                rel(k) = abs(num - ga_)/max(1, abs(ga_));
                detail(k, :) = [num, ga_];
            end

            err = max(rel);
            if err > 1e-6
                error('KAN 梯度校验失败：最大相对误差 %.3e', err);
            end
        end

        % ---------------- MLP 对照 ----------------

        function [net, hist] = mlpTrain(X, Y, H, opt)
        %MLPTRAIN 单隐层 tanh MLP（KAN 的对照基线），Adam 训练
            if nargin < 4, opt = struct(); end
            steps = 2000; lr0 = 1e-2; val = [];
            if isfield(opt,'steps'), steps = opt.steps; end
            if isfield(opt,'lr'),    lr0   = opt.lr;    end
            if isfield(opt,'val'),   val   = opt.val;   end

            nin = size(X, 2);
            rng(11);
            net.W1 = randn(nin, H)/sqrt(nin);
            net.b1 = zeros(1, H);
            net.W2 = randn(H, 1)/sqrt(H);
            net.b2 = 0;

            mW1 = zeros(size(net.W1)); mb1 = zeros(size(net.b1));
            mW2 = zeros(size(net.W2)); mb2 = 0;
            vW1 = mW1; vb1 = mb1; vW2 = mW2; vb2 = 0;

            hist.steps = 1; hist.train = 0; hist.val = 0;
            log_every = max(1, round(steps/50));
            b1 = 0.9; b2 = 0.999; epsA = 1e-8;
            N = size(X, 1);

            for it = 1:steps
                Z = tanh(X*net.W1 + net.b1);
                Yp = Z*net.W2 + net.b2;
                R = Yp - Y;
                loss = mean(R.^2);
                dY = 2*R/N;
                dW2 = Z'*dY;
                db2 = sum(dY);
                dZ  = dY*net.W2';
                dPre = dZ .* (1 - Z.^2);
                dW1 = X'*dPre;
                db1 = sum(dPre, 1);

                lr = lr0 * 0.5^floor((it-1)/(steps/4));
                [net.W1,mW1,vW1] = CIA.adam(net.W1,dW1,mW1,vW1,it,lr,b1,b2,epsA);
                [net.b1,mb1,vb1] = CIA.adam(net.b1,db1,mb1,vb1,it,lr,b1,b2,epsA);
                [net.W2,mW2,vW2] = CIA.adam(net.W2,dW2,mW2,vW2,it,lr,b1,b2,epsA);
                [net.b2,mb2,vb2] = CIA.adam(net.b2,db2,mb2,vb2,it,lr,b1,b2,epsA);

                if it == 1 || mod(it, log_every) == 0 || it == steps
                    hist.steps(end+1) = it;
                    hist.train(end+1) = loss;
                    if ~isempty(val)
                        hist.val(end+1) = sqrt(mean((CIA.mlpForward(net, val.X) - val.Y).^2));
                    else
                        hist.val(end+1) = NaN;
                    end
                end
            end
        end

        function Y = mlpForward(net, X)
        %MLPFORWARD MLP 前向计算
            Y = tanh(X*net.W1 + net.b1)*net.W2 + net.b2;
        end

        % ---------------- Sugeno 模糊单元 ----------------

        function fz = fuzzyFit(X, Y, nr, sigma)
        %FUZZYFIT 用 Sugeno 模糊系统拟合目标/全局趋势（后件参数岭回归）
        %   X: N×2 输入；Y: N×1 拟合目标；nr: 每输入隶属函数数；sigma: 高斯宽度
            fz.nr = nr;
            fz.sigma = sigma;
            fz.centers = linspace(-1, 1, nr);

            G = CIA.fuzzyFiring(X, fz);
            Phi = [G.*X(:,1), G.*X(:,2), G];
            lambda = 1e-8*size(Phi,1);
            fz.theta = (Phi'*Phi + lambda*eye(size(Phi,2)))\(Phi'*Y);
        end

        function dy = fuzzyEval(fz, X)
        %FUZZYEVAL Sugeno 模糊单元前向计算
            G = CIA.fuzzyFiring(X, fz);
            Phi = [G.*X(:,1), G.*X(:,2), G];
            dy = Phi*fz.theta;
        end

        function fis = fuzzyFis(fz)
        %FUZZYFIS 导出全局趋势模糊单元为 Fuzzy Logic Toolbox 的 FIS（供 evalfis 与 Simulink 使用）
        %   文件名与 FIS 内部名沿用 fuzzy_residual，以兼容 Simulink 的 PreLoadFcn 与 FLC 变量引用
            fis = sugfis('Name', 'FUZZY_RESIDUAL');
            fis = addInput(fis, [-1 1], 'Name', 'x1');
            fis = addInput(fis, [-1 1], 'Name', 'x2');
            fis = addOutput(fis, [-0.5 0.5], 'Name', 'dy');

            for i = 1:fz.nr
                fis = addMF(fis, 'x1', 'gaussmf', [fz.sigma fz.centers(i)], ...
                            'Name', sprintf('A%d', i));
                fis = addMF(fis, 'x2', 'gaussmf', [fz.sigma fz.centers(i)], ...
                            'Name', sprintf('B%d', i));
            end

            nRules = fz.nr^2;
            a1 = fz.theta(1:nRules);
            a2 = fz.theta(nRules+1:2*nRules);
            a0 = fz.theta(2*nRules+1:3*nRules);
            for k = 1:nRules
                fis = addMF(fis, 'dy', 'linear', [a1(k) a2(k) a0(k)], ...
                            'Name', sprintf('C%d', k));
            end

            fis.AndMethod = 'prod';
            fis.OrMethod = 'max';
            fis.ImpMethod = 'prod';
            fis.AggMethod = 'sum';
            fis.DefuzzMethod = 'wtaver';

            rules = zeros(nRules, 5);
            k = 0;
            for i = 1:fz.nr
                for j = 1:fz.nr
                    k = k + 1;
                    rules(k, :) = [i j k 1 1];
                end
            end
            fis = addRule(fis, rules);
        end

        function y = silu(x)
        %SILU SiLU 激活函数 b(x)=x/(1+e^{-x})
            y = x ./ (1 + exp(-x));
        end

        function y = dsilu(x)
        %DSILU SiLU 的导数
            s = 1 ./ (1 + exp(-x));
            y = s + x .* s .* (1 - s);
        end

        % ---------------- 进化控制单元 ----------------

        function best = gaStructure(P, D)
        %GASTRUCTURE 搜索模糊规则结构与 KAN 结构的组合
        %   适应度 = 验证集 RMSE + 1e-6×参数量；整数变量用 intcon 处理
            Dtr = D.train;
            Dv  = D.val;
            if size(Dtr.X, 1) > 700
                idx = round(linspace(1, size(Dtr.X, 1), 700));
                Dtr.X = Dtr.X(idx, :);
                Dtr.Y = Dtr.Y(idx);
            end

            nvars   = 5;
            intcon  = [1 3 4];
            nNr     = numel(P.ga.nr_opts);
            nW      = numel(P.ga.w_opts);
            nG      = numel(P.ga.G_opts);
            scores  = [];

            lb = [1,   P.ga.sigma(1), 1,  1,  P.ga.lambda_log(1)];
            ub = [nNr, P.ga.sigma(2), nW, nG, P.ga.lambda_log(2)];

            options = optimoptions('ga', ...
                'PopulationSize', P.ga.pop, ...
                'MaxGenerations', P.ga.gens, ...
                'SelectionFcn', {@selectiontournament, 2}, ...
                'MutationFcn', @mutationadaptfeasible, ...
                'MaxStallGenerations', 3, ...
                'FunctionTolerance', 1e-6, ...
                'Display', 'off');

            [x, fval] = ga(@fitness, nvars, [],[],[],[], lb, ub, [], intcon, options);

            best.nr      = P.ga.nr_opts(round(x(1)));
            best.sigma   = x(2);
            best.w       = P.ga.w_opts(round(x(3)));
            best.G       = P.ga.G_opts(round(x(4)));
            best.lambda  = 10^x(5);
            best.fval    = fval;
            best.x       = x;
            best.history = cummin(scores(:))';
            best.nEval   = numel(scores);

            function s = fitness(x)
                nr  = P.ga.nr_opts(round(x(1)));
                sg  = x(2);
                w   = P.ga.w_opts(round(x(3)));
                G   = P.ga.G_opts(round(x(4)));
                lam = 10^x(5);

                fz = CIA.fuzzyFit(Dtr.X, Dtr.Y, nr, sg);
                R  = Dtr.Y - CIA.fuzzyEval(fz, Dtr.X);

                old = rng;
                rng(4242);
                net = CIA.kanCreate([2 w 1], G, P.k);
                net = CIA.kanTrain(net, Dtr.X, R, ...
                    struct('steps', P.ga.steps, 'lr', 0.02, 'lambda', lam));
                rng(old);

                Yv   = CIA.fuzzyEval(fz, Dv.X) + CIA.kanForward(net, Dv.X);
                rmse = sqrt(mean((Yv - Dv.Y).^2));
                npar = 3*nr^2 + 3*w*(G+5);
                s    = rmse + 1e-6*npar;
                scores(end+1) = s; %#ok<AGROW>
            end
        end
    end

    methods (Static, Access = private)

        function B = basisRec(x, knots, p)
        %BASISREC Cox–de Boor 递推（区间左闭右开，最后区间含右端点）
            m = numel(knots);
            N = numel(x);
            x = min(max(x, knots(1)), knots(end));
            B = zeros(N, m-1);
            for i = 1:m-1
                if knots(i+1) > knots(i)
                    B(:,i) = (x >= knots(i)) & (x < knots(i+1));
                    if knots(i+1) == knots(end)
                        B(:,i) = B(:,i) | (x == knots(end));
                    end
                end
            end
            for d = 1:p
                Bnew = zeros(N, m-1-d);
                for i = 1:m-1-d
                    d1 = knots(i+d) - knots(i);
                    d2 = knots(i+d+1) - knots(i+1);
                    if d1 > 0
                        Bnew(:,i) = Bnew(:,i) + (x - knots(i))/d1 .* B(:,i);
                    end
                    if d2 > 0
                        Bnew(:,i) = Bnew(:,i) + (knots(i+d+1) - x)/d2 .* B(:,i+1);
                    end
                end
                B = Bnew;
            end
        end

        function G = fuzzyFiring(X, fz)
        %FUZZYFIRING 规则触发强度（乘积 t-范数，归一化）
            mu1 = zeros(size(X,1), fz.nr);
            mu2 = zeros(size(X,1), fz.nr);
            for i = 1:fz.nr
                mu1(:,i) = exp(-(X(:,1) - fz.centers(i)).^2/(2*fz.sigma^2));
                mu2(:,i) = exp(-(X(:,2) - fz.centers(i)).^2/(2*fz.sigma^2));
            end
            W = zeros(size(X,1), fz.nr^2);
            k = 0;
            for i = 1:fz.nr
                for j = 1:fz.nr
                    k = k + 1;
                    W(:,k) = mu1(:,i).*mu2(:,j);
                end
            end
            s = sum(W, 2);
            s(s < 1e-12) = 1;
            G = W./s;
        end

        function net = perturb(net, l, fld, i, j, mIdx, p0, h)
            if strcmp(fld, 'C')
                net.layers(l).C(i,j,mIdx) = p0 + h;
            else
                net.layers(l).(fld)(i,j) = p0 + h;
            end
        end

        function [p, m, v] = adam(p, g, m, v, t, lr, b1, b2, epsA)
            m = b1*m + (1-b1)*g;
            v = b2*v + (1-b2)*g.^2;
            p = p - lr*(m/(1-b1^t))./(sqrt(v/(1-b2^t)) + epsA);
        end
    end
end
