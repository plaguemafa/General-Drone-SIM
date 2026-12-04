%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                F5 控制分配 FCS_Mixer
% ---------------------------------------------------------------------
%  F5.1 效率矩阵求逆：单桨推力 Tr = Binv*[T; L; M; N]（Binv 由初始化预先计算）；
%  F5.2 饱和优先级：滚转/俯仰 > 总推力 > 偏航；
%  F5.3 推力 -> 油门逆模型（名义电机稳态模型）与飞行模式门控。
%  原理见 md\02_任务模块计算原理.md F5。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function [u, ActCmd] = FCS_Mixer(CtrlCmd, FCS) %#codegen
% 输入：CtrlCmd 力矩设定（CtrlCmdBus）
% 输出：u 电机油门 4x1 [0,1]；ActCmd 执行器指令（ActCmdBus：u T_r SatFlag YawScale）

    Mode     = CtrlCmd.Mode;
    Tmin     = FCS.Mix.Tmin;
    Tmax     = FCS.Mix.Tmax;
    u        = zeros(4,1);
    T_r      = zeros(4,1);
    SatFlag  = 0;
    YawScale = 1;

    if Mode >= 2 && Mode <= 5
        % ---------------- 闭环飞行：F5.1 + F5.2 ----------------
        Binv = FCS.Mix.Binv;
        tau  = CtrlCmd.Tau_sp(:);
        bT = Binv(:,1);  bL = Binv(:,2);  bM = Binv(:,3);  bN = Binv(:,4);

        % ① 滚转/俯仰分量；分布宽度超过推力可调范围时按比例缩小
        T_rp = bL*tau(1) + bM*tau(2);
        span = max(T_rp) - min(T_rp);
        if span > (Tmax - Tmin)
            T_rp = T_rp * (Tmax - Tmin) / span;
            SatFlag = SatFlag + 1;
        end

        % ② 总推力分量：沿 bT 方向的标量 c，限制在使各桨不越界的区间内（保滚转/俯仰）
        e    = bT / max(bT);                        % 总推力分配方向（X 型为全 1）
        c_d  = CtrlCmd.T_sp * max(bT);              % 期望值
        c_lo = max((Tmin - T_rp) ./ e);
        c_hi = min((Tmax - T_rp) ./ e);
        if c_lo > c_hi
            c = 0.5*(c_lo + c_hi);
        else
            c = min(max(c_d, c_lo), c_hi);
        end
        if abs(c - c_d) > 1e-9
            SatFlag = SatFlag + 2;
        end
        T_base = c*e + T_rp;

        % ③ 偏航分量：取使各桨不越界的最大保留系数 lambda ∈ [0,1]
        T_y = bN*tau(3);
        lambda = 1.0;
        for i = 1:4
            if T_y(i) > 1e-12
                lambda = min(lambda, (Tmax - T_base(i)) / T_y(i));
            elseif T_y(i) < -1e-12
                lambda = min(lambda, (Tmin - T_base(i)) / T_y(i));
            end
        end
        lambda = min(max(lambda, 0), 1);
        if lambda < 1
            SatFlag = SatFlag + 4;
        end
        YawScale = lambda;

        T_r = min(max(T_base + lambda*T_y, Tmin), Tmax);

        % ---------------- F5.3 推力 -> 油门 ----------------
        w = sqrt(T_r / (FCS.Model.KRho * FCS.Model.Ct));
        u = (w - FCS.Model.Wb) / FCS.Model.Cr;
        u = min(max(u, FCS.Model.IdleThr), FCS.Model.MaxThr);
    elseif Mode == 1
        % 解锁怠速
        u(:)   = FCS.Model.IdleThr;
        T_r(:) = Tmin;
    end
    % 模式 0（上锁）、6（着陆上锁）：电机停转，保持零输出

    ActCmd = struct('u',        u, ...
                    'T_r',      T_r, ...
                    'SatFlag',  SatFlag, ...
                    'YawScale', YawScale);
end
