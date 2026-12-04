%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                P4 环境 PLT_Env
% ---------------------------------------------------------------------
%  P4.1 重力（平面大地、常值 g）；P4.2 ISA 对流层大气密度；
%  P4.3 风场（常值风 + 1-cos 阵风，NED）。原理见 md\02_任务模块计算原理.md P4。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function [rho, W_ned, F_g, Alt] = PLT_Env(t, Xe, C_be, Quad, Env) %#codegen
% 输入：t 时间 s；Xe 位置 3x1 m（NED）；C_be 地->体方向余弦
% 输出：rho 大气密度 kg/m^3；W_ned 风速 3x1 m/s（NED）；F_g 机体系重力 3x1 N；Alt 海拔 m

    % P4.2 ISA 对流层密度，海拔限制在公式有效范围内
    Alt = Env.Alt0 - Xe(3);
    h   = min(max(Alt, -1000), 11000);
    rho = Env.Rho0 * (1 - 2.25577e-5*h)^4.25588;

    % P4.3 风场
    W_ned = Env.Wind.Const(:);
    tg = t - Env.Wind.GustT0;
    if Env.Wind.GustEnable ~= 0 && tg >= 0 && tg <= Env.Wind.GustDur
        W_ned = W_ned + 0.5 * Env.Wind.GustAmp(:) * (1 - cos(2*pi*tg/Env.Wind.GustDur));
    end

    % P4.1 重力在机体系的分量
    F_g = Quad.Mass * C_be * [0; 0; Env.g];
end
