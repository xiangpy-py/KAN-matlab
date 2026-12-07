# 复合智能函数逼近控制系统

用一个由 **模糊控制 + 神经控制（KAN）+ 进化控制** 三个单元组成的系统，逼近复杂函数
`f(x1,x2)=sin(3πx1)cos(2πx2)+0.5exp(−4(x1²+x2²))+0.3x1x2+0.2sin(3π(x1+x2))`，
并把逼近器用于闭环跟踪，验证其控制价值。

## 快速开始

```matlab
cd('C:\Users\xiangpanyuan\Documents\MATLAB\final_test')
run_all
```

一次运行约 5 分钟，依次完成：数据生成 → 三单元训练 → 逼近评估与出图 →
闭环跟踪 → Simulink 建模与一致性校验 → 控制框图。

## 三条命令看结果

```matlab
open('final_control.slx')      % Simulink 模型（含逼近支路与跟踪支路）
open('说明文档.html')           % 说明文档（可打印为 PDF）
checkSimulink                  % 重新校验 Simulink 与 MATLAB 的一致性
```

## 目录结构

```
CIA.m                    核心库：参数、目标函数、数据、KAN、MLP、模糊单元、GA、指标
trainSystem.m            三单元总装训练（GA -> 模糊 -> KAN）+ 数值自检
evaluateSystem.m         逼近评估与图 2–9
trackReference.m         闭环跟踪应用与图 10
buildSimulinkModel.m     程序化生成 final_control.slx（权重内联）
checkSimulink.m          Simulink 一致性校验与图 11–12
drawSystemDiagram.m      图 1 系统控制框图
run_all.m                一键全流程
final_control.slx        Simulink 模型
fuzzy_residual.fis       模糊单元设计文件
说明文档.md / .html      实验说明文档
figs/                    全部图片
results/                 指标表、校验记录、运行数据
models/                  训练好的网络与最优结构
tools/md2html.py         Markdown → HTML（生成说明书）
```

## 环境依赖

MATLAB R2025b，需 Simulink、Fuzzy Logic Toolbox、Global Optimization Toolbox。
KAN 与 MLP 均为从零实现，不依赖 Deep Learning Toolbox；中文显示使用 Microsoft YaHei，
无需 GPU、无需联网。

## 三个单元的分工

| 单元 | 做什么 | 实现要点 |
|---|---|---|
| 模糊控制 | 逼近全局低频趋势 | Sugeno，`n_r×n_r` 条规则，高斯隶属函数，线性后件岭回归 |
| 神经控制（KAN） | 逼近残差细节 | 边函数 `w_b·silu + w_s·Σc_iB_i`，Cox–de Boor 样条，解析梯度 + Adam + L1 |
| 进化控制 | 搜索结构与超参数 | 带整数约束的 GA，适应度 = 验证 RMSE + 复杂度惩罚 |

闭环里模糊与 KAN 都是前馈补偿（逆模型），PID 承担反馈，GA 负责离线结构与参数整定；整体是前馈-反馈复合控制。

## 结果概要

| 模型 | 测试 RMSE | 参数量 |
|---|---|---|
| MLP（参数量相近） | 9.25e-2 | 409 |
| 仅模糊单元 | 3.85e-2 | 147 |
| 仅 KAN（同结构） | 7.29e-3 | 408 |
| 复合系统 | 2.60e-3 | 555 |

详见 `results/metrics.txt` 与 `说明文档.html`。
