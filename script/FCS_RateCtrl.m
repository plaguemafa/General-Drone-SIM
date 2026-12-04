%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                F4 角速率控制 FCS_RateCtrl
% ---------------------------------------------------------------------
%  F4.1 PID：比例、积分作用于误差，微分作用于测量值并经一阶低通；
%  F4.2 积分限幅，非飞行模式（0、1、6）清零；
%  F4.3 期望角加速度乘名义惯量得力矩设定，叠加陀螺耦合前馈 w x (J w)。
%  增益为加速度量纲（决策 D5）。原理与增益设计依据见 md\02_任务模块计算原理.md F4。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function CtrlCmd = FCS_RateCtrl(RateCmd, Nav, FCS) %#codegen
% 输入：RateCmd 角速率设定（RateCmdBus）；Nav 导航总线（NavBus，使用陀螺角速率）
% 输出：CtrlCmd 力矩设定（CtrlCmdBus：Mode Tau_sp T_sp e_w）

    persistent i_w w_prev dw_f
    w = Nav.Rate(:);
    if isempty(i_w)
        i_w    = zeros(3,1);                    % 积分量（角加速度量纲）
        w_prev = w;                             % 首拍以当前测量初始化，避免微分冲击
        dw_f   = zeros(3,1);                    % 滤波后的角速率导数
    end

    dt   = FCS.Ts.Rate;
    Mode = RateCmd.Mode;
    e_w  = RateCmd.Rate_sp(:) - w;

    % F4.1 测量值微分 + 一阶低通
    alpha = dt / (dt + 1/(2*pi*FCS.Rate.DLpfHz));
    dw_f  = dw_f + alpha * ((w - w_prev)/dt - dw_f);
    w_prev = w;

    if Mode >= 2 && Mode <= 5
        % F4.2 积分与限幅
        i_w = i_w + FCS.Rate.Ki(:) .* e_w * dt;
        i_w = min(max(i_w, -FCS.Rate.IntLim(:)), FCS.Rate.IntLim(:));

        % F4.3 期望角加速度 -> 力矩
        acc_sp = FCS.Rate.Kp(:) .* e_w + i_w - FCS.Rate.Kd(:) .* dw_f;
        J      = FCS.Model.J;
        Tau    = J*acc_sp + FCS.Rate.GyroFF * cross(w, J*w);
    else
        i_w = zeros(3,1);
        Tau = zeros(3,1);
    end

    CtrlCmd = struct('Mode',   Mode, ...
                     'Tau_sp', Tau, ...
                     'T_sp',   RateCmd.T_sp, ...
                     'e_w',    e_w);
end
