%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                P3 机体气动 PLT_Aero
% ---------------------------------------------------------------------
%  P3.1 平动二次阻力；P3.2 转动二次阻尼与气动中心偏置力矩。
%  算法与 Muti 参考模型 Body AeroCenter 一致，另加密度修正（开关与旋翼共用
%  Quad.Rotor.RhoCorr）。原理见 md\02_任务模块计算原理.md P3。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function [F_aero, M_aero, Va_b] = PLT_Aero(Vb, wb, C_be, W_ned, rho, Quad) %#codegen
% 输入：Vb 机体速度 3x1 m/s；wb 机体角速度 3x1 rad/s；C_be 地->体方向余弦；
%       W_ned 风速 3x1 m/s（NED）；rho 大气密度 kg/m^3
% 输出：F_aero 气动力 3x1 N；M_aero 气动力矩 3x1 N*m；Va_b 相对空气速度 3x1 m/s

    wb = wb(:);

    % 相对空气速度：机体速度减去风速在机体系的投影
    Va_b = Vb(:) - C_be * W_ned(:);

    k_rho = 1.0;
    if Quad.Rotor.RhoCorr ~= 0
        k_rho = rho / Quad.Rotor.RhoRef;
    end

    % P3.1 平动阻力（逐轴二次）
    F_aero = -k_rho * Quad.Aero.Cd * Va_b .* abs(Va_b);

    % P3.2 气动中心位于 [0; 0; -D]（重心在气动中心下方 D），偏置力矩 = r_a x F
    D = Quad.Aero.Dearo;
    M_aero = [ D * F_aero(2);
              -D * F_aero(1);
               0] ...
             - k_rho * Quad.Aero.CCm(:) .* wb .* abs(wb);
end
