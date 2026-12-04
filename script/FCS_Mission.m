%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                F1 任务规划 FCS_Mission
% ---------------------------------------------------------------------
%  F1.1 飞行模式状态机：0 上锁 -> 1 怠速 -> 2 起飞 -> 3 航点 / 4 姿态测试 -> 5 降落 -> 6 着陆上锁
%  F1.2 航点序列管理：设定点到达航点且实际位置进入接受半径后悬停计时，满时切换；
%  F1.3 设定点平滑：位置按限速趋近目标并输出速度前馈，航向按角速率限幅趋近；
%  F1.4 着陆检测：降落中垂向速度很小且设定点低于实际位置超过门限，持续一段时间判定着陆。
%  原理见 md\02_任务模块计算原理.md F1。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function MisCmd = FCS_Mission(t, Nav, Mission, FCS) %#codegen
% 输入：t 时间 s；Nav 导航总线（NavBus）
% 输出：MisCmd 任务规划输出（MisCmdBus：Mode Pos_sp Vel_ff Yaw_sp YawRate_ff Att_test WpIdx PosErr）

    persistent mode p_sp yaw_sp p_to wp_idx hold_t phase_t land_t att_phase att_t
    pos = Nav.Pos(:);
    vel = Nav.Vel(:);
    yaw = Nav.Euler(3);
    if isempty(mode)
        mode = 0;  p_sp = pos;  yaw_sp = yaw;  p_to = pos;  wp_idx = 1;
        hold_t = 0;  phase_t = 0;  land_t = 0;  att_phase = 0;  att_t = 0;
    end

    dt         = FCS.Ts.Mission;
    nWP        = size(Mission.WP, 1);
    vel_ff     = zeros(3,1);
    yawrate_ff = 0;
    att_test   = zeros(3,1);

    switch mode
        case 0      % 上锁：设定点跟随实际状态
            p_sp = pos;  yaw_sp = yaw;  p_to = pos;
            if t >= Mission.T_Arm
                mode = 1;  phase_t = 0;
            end

        case 1      % 解锁怠速
            p_sp = pos;  yaw_sp = yaw;  p_to = pos;
            phase_t = phase_t + dt;
            if phase_t >= Mission.T_Spool
                mode = 2;  hold_t = 0;
            end

        case 2      % 起飞：设定点以起飞速度升至起飞高度，高度稳定后进入任务
            tgt = [p_to(1); p_to(2); -Mission.TakeoffAlt];
            [p_sp, vel_ff] = localStep(p_sp, tgt, Mission.V_Takeoff, dt);
            if localNorm(p_sp - tgt) < 1e-6 && abs(pos(3) - tgt(3)) < Mission.HoldZTol ...
                    && abs(vel(3)) < Mission.HoldVzTol
                hold_t = hold_t + dt;
            else
                hold_t = 0;
            end
            if hold_t >= Mission.HoldTime
                hold_t = 0;  wp_idx = 1;
                if Mission.Type == 2
                    mode = 4;  att_phase = 0;  att_t = 0;
                else
                    mode = 3;
                end
            end

        case 3      % 航点任务
            wp  = Mission.WP(wp_idx, :);
            tgt = wp(1:3).';
            [p_sp, vel_ff]       = localStep(p_sp, tgt, Mission.V_Cruise, dt);
            [yaw_sp, yawrate_ff] = localYawStep(yaw_sp, wp(4)*pi/180, Mission.YawRate, dt);
            if localNorm(p_sp - tgt) < 1e-6 && localNorm(pos - tgt) < Mission.AccRadius
                hold_t = hold_t + dt;
            else
                hold_t = 0;
            end
            if hold_t >= wp(5)
                hold_t = 0;
                if wp_idx < nWP
                    wp_idx = wp_idx + 1;
                else
                    mode = 5;  land_t = 0;
                end
            end

        case 4      % 姿态阶跃测试：测试序列（只闭环垂向）-> 当前位置定点悬停 -> 降落
            if att_phase == 0
                att_t = att_t + dt;
                [row, done] = localAttRow(Mission.AttTest, att_t);
                if done
                    att_phase = 1;  hold_t = 0;
                    p_sp = [pos(1); pos(2); p_sp(3)];
                else
                    att_test  = Mission.AttTest(row, 2:4).' * pi/180;
                    p_sp(1:2) = pos(1:2);               % 水平设定点跟随实际位置，切回定点时无跳变
                end
            else
                hold_t = hold_t + dt;
                if hold_t >= Mission.AttTestPosHold
                    mode = 5;  land_t = 0;
                end
            end

        case 5      % 降落：设定点以降落速度下移（至多低于实际位置 1 m），检测着陆
            p_sp(3) = min(p_sp(3) + Mission.V_Land*dt, pos(3) + 1.0);
            vel_ff  = [0; 0; Mission.V_Land];
            if abs(vel(3)) < FCS.Land.VzDet && (p_sp(3) - pos(3)) > FCS.Land.DzDet
                land_t = land_t + dt;
            else
                land_t = 0;
            end
            if land_t >= FCS.Land.TDet
                mode = 6;
            end

        otherwise   % 6 着陆上锁
            p_sp = pos;
    end

    out_mode = mode;
    if mode == 4 && att_phase == 1
        out_mode = 3;                               % 测试后定点悬停按位置模式控制
    end

    MisCmd = struct('Mode',       out_mode, ...
                    'Pos_sp',     p_sp, ...
                    'Vel_ff',     vel_ff, ...
                    'Yaw_sp',     yaw_sp, ...
                    'YawRate_ff', yawrate_ff, ...
                    'Att_test',   att_test, ...
                    'WpIdx',      wp_idx, ...
                    'PosErr',     localNorm(pos - p_sp));
end

%% ---------------------------- 本地函数 ----------------------------
function [p, v] = localStep(p, tgt, vmax, dt)
% F1.3 设定点按限速 vmax 趋近目标，v 为设定点变化率（速度前馈）
    d = tgt - p;
    n = localNorm(d);
    s = vmax * dt;
    if n <= s
        v = d / dt;
        p = tgt;
    else
        v = d * (vmax / n);
        p = p + d * (s / n);
    end
end

function [y, r] = localYawStep(y, tgt, rmax, dt)
% F1.3 航向设定按最短方向、限速 rmax 趋近目标，r 为偏航角速率前馈
    d = atan2(sin(tgt - y), cos(tgt - y));
    s = rmax * dt;
    if abs(d) <= s
        r = d / dt;
        y = tgt;
    else
        r = sign(d) * rmax;
        y = y + sign(d) * s;
    end
    y = atan2(sin(y), cos(y));
end

function [row, done] = localAttRow(T, t)
% 姿态测试序列：按累计持续时间查找当前行
    row  = size(T, 1);
    done = true;
    acc  = 0;
    for i = 1:size(T, 1)
        acc = acc + T(i, 1);
        if t <= acc
            row  = i;
            done = false;
            break;
        end
    end
end

function n = localNorm(v)
    n = sqrt(v.' * v);
end
