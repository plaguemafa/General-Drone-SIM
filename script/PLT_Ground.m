%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                P5 地面接触 PLT_Ground
% ---------------------------------------------------------------------
%  4 支脚独立接触：P5.1 支脚位置、速度与穿透检测；P5.2 法向弹簧阻尼（只推不拉）；
%  P5.3 切向正则化库仑摩擦。取代 Muti 参考模型的质心单点支撑（决策 D6）。
%  原理与参数选取见 md\02_任务模块计算原理.md P5。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function [F_gnd, M_gnd, n_contact] = PLT_Ground(Xe, Ve, C_be, wb, Quad, Env) %#codegen
% 输入：Xe 位置、Ve 速度 3x1（NED）；C_be 地->体方向余弦；wb 角速度 3x1 rad/s
% 输出：F_gnd 地面接触合力 3x1 N（机体系）；M_gnd 接触合力矩 3x1 N*m；n_contact 着地支脚数

    C_eb = C_be.';
    F_gnd = zeros(3,1);
    M_gnd = zeros(3,1);
    n_contact = 0;

    for j = 1:size(Quad.Gear.Pos, 2)
        r = Quad.Gear.Pos(:, j);                     % 支脚位置（机体系）
        p = Xe(:) + C_eb * r;                        % P5.1 支脚位置（NED）
        v = Ve(:) + C_eb * cross(wb(:), r);          %      支脚速度（NED）
        delta = p(3) - Env.GroundZ;                  %      穿透深度，正值表示穿入地面
        if delta > 0
            Fn = max(0, Quad.Gear.K*delta + Quad.Gear.C*v(3));   % P5.2 法向力，只推不拉
            vt = v(1:2);
            Ft = -Quad.Gear.Mu * Fn * vt / sqrt(vt.'*vt + Quad.Gear.Veps^2); % P5.3 切向摩擦
            Fb_j  = C_be * [Ft; -Fn];                % 地面系 -> 机体系（法向力向上为 -z）
            F_gnd = F_gnd + Fb_j;
            M_gnd = M_gnd + cross(r, Fb_j);
            n_contact = n_contact + 1;
        end
    end
end
