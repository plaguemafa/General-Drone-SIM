%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                P2 旋翼力与力矩 PLT_Rotor
% ---------------------------------------------------------------------
%  P2.1 推力与反扭矩（含密度修正）；P2.2 X 布局力矩合成；
%  P2.3 陀螺力矩 -w x h（转子加速反扭矩 -Jm*sum(d*dw) 由 PLT_Rotor 子系统内
%  Rotor_AccTorque 增益块计算，使推力通路不对油门直接馈通，避免代数环）。
%  符号约定与推导见 md\02_任务模块计算原理.md P2。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function [F_rot, M_rot, T_i] = PLT_Rotor(w, wb, rho, Quad) %#codegen
% 输入：w 电机转速 4x1 rad/s；wb 机体角速度 3x1 rad/s；rho 大气密度 kg/m^3
% 输出：F_rot 旋翼合力 3x1 N；M_rot 旋翼合力矩 3x1 N*m（不含转子加速反扭矩）；
%       T_i 单桨推力 4x1 N

    w  = w(:);
    wb = wb(:);

    % P2.1 推力与反扭矩：标定密度取原点海拔 ISA 密度，起飞点处修正系数为 1
    k_rho = 1.0;
    if Quad.Rotor.RhoCorr ~= 0
        k_rho = rho / Quad.Rotor.RhoRef;
    end
    T_i = k_rho * Quad.Rotor.Ct * w.^2;         % 单桨推力 N
    Q_i = k_rho * Quad.Rotor.Cm * w.^2;         % 单桨反扭矩大小 N*m

    % P2.2 X 布局力矩合成：r_i x [0; 0; -T_i] = [-y_i*T_i; x_i*T_i; 0]
    x = Quad.Arm.Pos(1,:).';
    y = Quad.Arm.Pos(2,:).';
    d = Quad.Arm.Dir(:);                        % -1:俯视逆时针 1:俯视顺时针
    F_rot = [0; 0; -sum(T_i)];
    L_T = -sum(y .* T_i);
    M_T =  sum(x .* T_i);
    N_Q = -sum(d .* Q_i);                       % 反扭矩与转子转向相反

    % P2.3 陀螺力矩：-w x h，h = [0; 0; Jm*sum(d*w)]
    h_z = Quad.Motor.Jm * sum(d .* w) * Quad.Rotor.GyroEnable;
    M_rot = [L_T - wb(2)*h_z;
             M_T + wb(1)*h_z;
             N_Q];
end
