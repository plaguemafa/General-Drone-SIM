%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                F3 姿态控制 FCS_AttCtrl
% ---------------------------------------------------------------------
%  F3.1 倾转优先的四元数姿态误差：先对齐推力轴（滚转/俯仰），再按权重 w_psi
%       修正偏航（与 PX4 AttitudeControl 同一算法）；
%  F3.2 比例律、偏航角速率前馈与逐轴角速率限幅。
%  四元数约定：体->地，标量在前，Hamilton 乘法。原理见 md\02_任务模块计算原理.md F3。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function RateCmd = FCS_AttCtrl(AttCmd, Nav, FCS) %#codegen
% 输入：AttCmd 姿态设定（AttCmdBus）；Nav 导航总线（NavBus，使用四元数）
% 输出：RateCmd 角速率设定（RateCmdBus：Mode Rate_sp T_sp e_q）

    q  = localNormalize(Nav.Quat(:));
    qd = localNormalize(AttCmd.q_sp(:));

    Kp    = FCS.Att.KpRP;
    yaw_w = min(max(FCS.Att.KpYaw / Kp, 0), 1);     % 偏航权重

    % F3.1 推力轴对齐的“简化期望姿态” qd_red
    R    = localQuat2Ceb(q);
    Rd   = localQuat2Ceb(qd);
    e_z  = R(:,3);                                  % 当前机体 z 轴（地面系）
    e_zd = Rd(:,3);                                 % 期望机体 z 轴（地面系）
    qd_red = localQuatFromTwoVectors(e_z, e_zd);
    if abs(qd_red(2)) > 1 - 1e-5 || abs(qd_red(3)) > 1 - 1e-5
        qd_red = qd;                                % 推力轴接近反向：直接用完整期望姿态
    else
        qd_red = localQuatMul(qd_red, q);
    end

    % 按偏航权重混合完整期望姿态与简化期望姿态
    q_mix = localQuatMul(localQuatInv(qd_red), qd);
    if q_mix(1) < 0
        q_mix = -q_mix;
    end
    q_mix(1) = min(max(q_mix(1), -1), 1);
    q_mix(4) = min(max(q_mix(4), -1), 1);
    qd = localQuatMul(qd_red, [cos(yaw_w*acos(q_mix(1))); 0; 0; sin(yaw_w*asin(q_mix(4)))]);

    % 姿态误差：qe = q^-1 ⊗ qd，取 2*sgn(qe0)*矢量部
    qe = localQuatMul(localQuatInv(q), qd);
    if qe(1) < 0
        e_q = -2*qe(2:4);
    else
        e_q =  2*qe(2:4);
    end

    % F3.2 比例律 + 偏航角速率前馈（地面系 z 轴角速率投影到机体系）+ 限幅
    Rate_sp = Kp * e_q + R.' * [0; 0; 1] * AttCmd.YawRate_ff;
    Rmax    = FCS.Att.RateMax(:);
    Rate_sp = min(max(Rate_sp, -Rmax), Rmax);

    RateCmd = struct('Mode',    AttCmd.Mode, ...
                     'Rate_sp', Rate_sp, ...
                     'T_sp',    AttCmd.T_sp, ...
                     'e_q',     e_q);
end

%% ---------------------------- 本地函数 ----------------------------
function q = localNormalize(q)
    n = sqrt(q.'*q);
    if n > 1e-12
        q = q / n;
    else
        q = [1; 0; 0; 0];
    end
end

function r = localQuatMul(p, q)
% Hamilton 乘法 r = p ⊗ q（标量在前）
    r = [p(1)*q(1) - p(2)*q(2) - p(3)*q(3) - p(4)*q(4);
         p(1)*q(2) + p(2)*q(1) + p(3)*q(4) - p(4)*q(3);
         p(1)*q(3) - p(2)*q(4) + p(3)*q(1) + p(4)*q(2);
         p(1)*q(4) + p(2)*q(3) - p(3)*q(2) + p(4)*q(1)];
end

function qi = localQuatInv(q)
    qi = [q(1); -q(2); -q(3); -q(4)];
end

function C_eb = localQuat2Ceb(q)
    q0 = q(1);  q1 = q(2);  q2 = q(3);  q3 = q(4);
    C_eb = [q0^2+q1^2-q2^2-q3^2, 2*(q1*q2-q0*q3),     2*(q1*q3+q0*q2);
            2*(q1*q2+q0*q3),     q0^2-q1^2+q2^2-q3^2, 2*(q2*q3-q0*q1);
            2*(q1*q3-q0*q2),     2*(q2*q3+q0*q1),     q0^2-q1^2-q2^2+q3^2];
end

function q = localQuatFromTwoVectors(a, b)
% 把单位向量 a 转到 b 的最短旋转（地面系表示）
    cr = cross(a, b);
    dt = dot(a, b);
    if sqrt(cr.'*cr) < 1e-6 && dt < 0
        % 反向：取与 a 最不平行的坐标轴构造旋转轴
        aa = abs(a);
        if aa(1) < aa(2)
            if aa(1) < aa(3), ax = [1;0;0]; else, ax = [0;0;1]; end
        else
            if aa(2) < aa(3), ax = [0;1;0]; else, ax = [0;0;1]; end
        end
        q = [0; cross(a, ax)];
    else
        q = [dt + sqrt((a.'*a)*(b.'*b)); cr];
    end
    q = localNormalize(q);
end
