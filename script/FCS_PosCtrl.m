%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                F2 位置控制 FCS_PosCtrl
% ---------------------------------------------------------------------
%  F2.1 位置环：比例 + 速度前馈，水平速度按矢量模长限幅，垂向上升/下降分别限幅；
%  F2.2 速度环：PID（微分作用于测量值并低通），条件积分抗饱和；
%  F2.3 推力矢量：F = m*(a - g*e3)，倾角限幅，总推力优先保证垂向加速度；
%  F2.4 姿态设定：推力轴 + 航向 -> 方向余弦 -> 四元数（与 PX4 bodyzToAttitude 一致）。
%  姿态测试模式（4）只闭环垂向，姿态取测试指令。原理见 md\02_任务模块计算原理.md F2。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function AttCmd = FCS_PosCtrl(MisCmd, Nav, FCS) %#codegen
% 输入：MisCmd 任务规划输出（MisCmdBus）；Nav 导航总线（NavBus）
% 输出：AttCmd 姿态设定（AttCmdBus：Mode q_sp T_sp YawRate_ff）

    persistent i_v v_prev dv_f
    vel = Nav.Vel(:);
    if isempty(i_v)
        i_v    = zeros(3,1);                    % 速度环积分量（加速度量纲）
        v_prev = vel;
        dv_f   = zeros(3,1);
    end

    dt   = FCS.Ts.Pos;
    m    = FCS.Model.Mass;
    g    = FCS.Model.g;
    Mode = MisCmd.Mode;
    pos  = Nav.Pos(:);
    eul  = Nav.Euler(:);

    % 速度测量微分 + 一阶低通（各模式均更新，保证切换时无冲击）
    alpha  = dt / (dt + 1/(2*pi*FCS.Vel.DLpfHz));
    dv_f   = dv_f + alpha * ((vel - v_prev)/dt - dv_f);
    v_prev = vel;

    if Mode >= 2 && Mode <= 5
        % ---------------- F2.1 位置环 ----------------
        vel_sp = FCS.Pos.Kp(:) .* (MisCmd.Pos_sp(:) - pos) + MisCmd.Vel_ff(:);
        nxy = sqrt(vel_sp(1)^2 + vel_sp(2)^2);
        if nxy > FCS.Pos.VelMaxXY
            vel_sp(1:2) = vel_sp(1:2) * FCS.Pos.VelMaxXY / nxy;
        end
        vel_sp(3) = min(max(vel_sp(3), -FCS.Pos.VelUp), FCS.Pos.VelDown);

        % ---------------- F2.2 速度环 ----------------
        e_v = vel_sp - vel;
        if Mode == 4
            e_v(1:2) = 0;                       % 姿态测试：水平速度环不参与
        end
        acc_sp = FCS.Vel.Kp(:) .* e_v + i_v - FCS.Vel.Kd(:) .* dv_f;
        if Mode == 4
            acc_sp(1:2) = 0;
        end
        sat_xy = false;
        axy = sqrt(acc_sp(1)^2 + acc_sp(2)^2);
        if axy > FCS.Vel.AccMaxXY
            acc_sp(1:2) = acc_sp(1:2) * FCS.Vel.AccMaxXY / axy;
            sat_xy = true;
        end

        % ---------------- F2.3 推力矢量与倾角限幅 ----------------
        F_sp = m * (acc_sp - [0; 0; g]);
        nF = sqrt(F_sp.'*F_sp);
        if nF > 1e-6
            b3 = -F_sp / nF;
        else
            b3 = [0; 0; 1];
        end
        if b3(3) < cos(FCS.Vel.TiltMax)
            hxy = sqrt(b3(1)^2 + b3(2)^2);
            if hxy > 1e-9
                b3 = [sin(FCS.Vel.TiltMax) * b3(1:2) / hxy; cos(FCS.Vel.TiltMax)];
            else
                b3 = [0; 0; 1];
            end
            sat_xy = true;
        end

        if Mode == 4
            % 姿态测试：姿态取测试指令，总推力按实测倾角补偿垂向分量
            att  = MisCmd.Att_test(:);
            q_sp = localEuler2Quat([att(1); att(2); MisCmd.Yaw_sp + att(3)]);
            cth  = max(cos(eul(1)) * cos(eul(2)), 0.5);
            T_raw = m * (g - acc_sp(3)) / cth;
        else
            T_raw = m * (g - acc_sp(3)) / b3(3);
            q_sp  = localBodyzToQuat(b3, MisCmd.Yaw_sp);
        end
        T_sp = min(max(T_raw, FCS.Thr.Min), FCS.Thr.Max);

        % ---------------- 积分更新（条件积分抗饱和） ----------------
        di = FCS.Vel.Ki(:) .* e_v * dt;
        % 垂向：推力饱和且误差继续要求同方向时停止积分（NED：e_v(3)<0 需要更大推力）
        if (T_sp >= FCS.Thr.Max && e_v(3) < 0) || (T_sp <= FCS.Thr.Min && e_v(3) > 0)
            di(3) = 0;
        end
        % 水平：加速度或倾角饱和时停止积分
        if sat_xy
            di(1:2) = 0;
        end
        i_v = i_v + di;
        i_v(1:2) = min(max(i_v(1:2), -FCS.Vel.IntLimXY), FCS.Vel.IntLimXY);
        i_v(3)   = min(max(i_v(3),   -FCS.Vel.IntLimZ),  FCS.Vel.IntLimZ);
    else
        % 上锁、怠速、着陆上锁：保持当前航向的水平姿态，积分清零
        i_v  = zeros(3,1);
        q_sp = localEuler2Quat([0; 0; eul(3)]);
        T_sp = 0;
    end

    AttCmd = struct('Mode',       Mode, ...
                    'q_sp',       q_sp, ...
                    'T_sp',       T_sp, ...
                    'YawRate_ff', MisCmd.YawRate_ff);
end

%% ---------------------------- 本地函数 ----------------------------
function q = localBodyzToQuat(b3, yaw)
% F2.4 期望机体 z 轴 + 航向 -> 方向余弦 [b1 b2 b3] -> 四元数（体->地）
    y_C = [-sin(yaw); cos(yaw); 0];
    b1  = cross(y_C, b3);
    if b3(3) < 0
        b1 = -b1;                               % 倒飞时保持机头朝前
    end
    n1 = sqrt(b1.'*b1);
    if n1 < 1e-6
        b1 = [0; 0; 1];
    else
        b1 = b1 / n1;
    end
    b2 = cross(b3, b1);
    q  = localDcm2Quat([b1, b2, b3]);
end

function q = localDcm2Quat(C)
% 体->地方向余弦 -> 四元数（Shepperd 方法，q0 >= 0）
    tr = C(1,1) + C(2,2) + C(3,3);
    if tr > 0
        s = 2*sqrt(1 + tr);
        q = [0.25*s; (C(3,2)-C(2,3))/s; (C(1,3)-C(3,1))/s; (C(2,1)-C(1,2))/s];
    elseif C(1,1) > C(2,2) && C(1,1) > C(3,3)
        s = 2*sqrt(1 + C(1,1) - C(2,2) - C(3,3));
        q = [(C(3,2)-C(2,3))/s; 0.25*s; (C(1,2)+C(2,1))/s; (C(1,3)+C(3,1))/s];
    elseif C(2,2) > C(3,3)
        s = 2*sqrt(1 + C(2,2) - C(1,1) - C(3,3));
        q = [(C(1,3)-C(3,1))/s; (C(1,2)+C(2,1))/s; 0.25*s; (C(2,3)+C(3,2))/s];
    else
        s = 2*sqrt(1 + C(3,3) - C(1,1) - C(2,2));
        q = [(C(2,1)-C(1,2))/s; (C(1,3)+C(3,1))/s; (C(2,3)+C(3,2))/s; 0.25*s];
    end
    q = q / sqrt(q.'*q);
    if q(1) < 0
        q = -q;
    end
end

function q = localEuler2Quat(e)
% ZYX 欧拉角 -> 四元数（体->地，标量在前，q0 >= 0）
    h = e / 2;
    q = [cos(h(1))*cos(h(2))*cos(h(3)) + sin(h(1))*sin(h(2))*sin(h(3));
         sin(h(1))*cos(h(2))*cos(h(3)) - cos(h(1))*sin(h(2))*sin(h(3));
         cos(h(1))*sin(h(2))*cos(h(3)) + sin(h(1))*cos(h(2))*sin(h(3));
         cos(h(1))*cos(h(2))*sin(h(3)) - sin(h(1))*sin(h(2))*cos(h(3))];
    if q(1) < 0
        q = -q;
    end
end
