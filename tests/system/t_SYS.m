classdef t_SYS < matlab.unittest.TestCase
% t_SYS  系统验收测试（SYS-01 ~ SYS-07、SYS-09），判据见 md\04_验收节点.md 第 5 节。
%   在整机闭环模型上运行任务剖面（关闭可视化），按量化指标判定。
%   SYS-08、SYS-10 依赖三维可视化分系统，待 VIZ 实建后补充。
%
%                                               ——————opus 20261203

    properties
        Base        % 默认任务运行结果（多个测试共用）
        P
    end

    methods (TestClassSetup)
        function runDefault(tc)
            evalin('base', 'QuadX_Flight_Sim_Init;');
            load_system('QuadX_Flight_Sim');
            tc.P = QX_LoadParams();
            tc.Base = t_SYS.simRun(t_SYS.si());
        end
    end

    methods (Test)
        function SYS_01_TakeoffHover(tc)
            M = tc.P.Mission;  M.WP = [0 0 -5 0 10];                 % 起飞后悬停 10 s 再降落
            r = t_SYS.simRun(t_SYS.si().setVariable('Mission', M));
            k2 = (r.mode == 2);
            tc.verifyLessThan(max(r.tilt(k2)), 10, '起飞过程倾角过大');
            tc.verifyLessThan((max(-r.xe(:,3)) - 5)/5, 0.10, '起飞高度超调超过 10%');
            t3 = r.t(find(r.mode == 3, 1));
            w = r.t >= t3 + 2 & r.t <= t3 + 10;                       % 悬停稳态窗口
            tc.verifyLessThan(max(abs(r.xe(w,3) + 5)), 0.10, '悬停高度误差超限');
            tc.verifyLessThan(max(hypot(r.xe(w,1), r.xe(w,2))), 0.10, '悬停水平偏差超限');
        end

        function SYS_02_WaypointMission(tc)
            r = tc.Base;  WP = tc.P.Mission.WP;
            tc.verifyTrue(any(r.mode == 6), '任务未在仿真时长内完成');
            for k = 1:size(WP, 1)
                sel = (r.wp == k) & (r.mode == 3);
                d = min(sqrt(sum((r.xe(sel,:) - WP(k,1:3)).^2, 2)));
                tc.verifyLessThan(d, 0.5, sprintf('航点 %d 到达误差超限', k));
            end
            xt = [];                                                 % 航段横向偏差
            for k = 2:size(WP, 1)
                sel = (r.wp == k) & (r.mode == 3);
                a = WP(k-1,1:3);  b = WP(k,1:3);  ab = (b - a)/max(norm(b - a), eps);
                p = r.xe(sel,:) - a;  s = p*ab.';
                on = s > 0.5 & s < norm(b - a) - 0.5;
                xt = [xt; sqrt(sum((p(on,:) - s(on)*ab).^2, 2))]; %#ok<AGROW>
            end
            tc.verifyLessThan(sqrt(mean(xt.^2)), 0.3, '航段横向偏差均方根超限');
        end

        function SYS_03_AttitudeStep(tc)
            M = tc.P.Mission;  M.Type = 2;
            r = t_SYS.simRun(t_SYS.si().setVariable('Mission', M).setVariable('Sim_T', 40));
            t4 = r.t(find(r.mode == 4, 1));
            T = M.AttTest;  tStart = t4 + [0; cumsum(T(1:end-1,1))];
            for ax = 1:2                                              % 滚转、俯仰 10 度阶跃
                row = 2*ax - 1;  sel = r.t >= tStart(row) & r.t < tStart(row) + T(row,1);
                [tr, os, ess] = t_SYS.stepMetrics(r.t(sel) - tStart(row), r.eul(sel,ax), T(row, ax+1));
                tc.verifyLessThan(tr, 0.6, sprintf('轴 %d 上升时间超限', ax));
                tc.verifyLessThan(os, 0.15, sprintf('轴 %d 超调超限', ax));
                tc.verifyLessThan(ess, 0.5, sprintf('轴 %d 稳态误差超限', ax));
            end
            row = 5;  yaw0 = r.eul(find(r.t >= tStart(row), 1), 3);
            k = find(r.t >= tStart(row) + 2, 1);
            dy = atan2(sind(r.eul(k,3) - yaw0 - T(row,4)), cosd(r.eul(k,3) - yaw0 - T(row,4)))*180/pi;
            tc.verifyLessThan(abs(dy), 2, '偏航 30 度阶跃 2 s 内未进入 ±2 度');
        end

        function SYS_04_LandingDisarm(tc)
            r = tc.Base;  k5 = find(r.mode == 5, 1);
            kt = k5 - 1 + find(r.gc(k5:end) > 0, 1);                  % 触地时刻
            tc.verifyLessThan(abs(r.ve(kt,3)), 0.8, '触地垂向速度超限');
            k6 = find(r.mode == 6, 1);
            tc.verifyLessThan(r.t(k6) - r.t(kt), 2.0, '触地后未在 2 s 内上锁');
            WP = tc.P.Mission.WP(end, :);
            tc.verifyLessThan(hypot(r.xe(end,1) - WP(1), r.xe(end,2) - WP(2)), 0.3, '着陆点偏差超限');
        end

        function SYS_05_WindRejection(tc)
            M = tc.P.Mission;  M.WP = [0 0 -5 0 20];
            E = tc.P.Env;  E.Wind.Const = [3 0 0];  E.Wind.GustEnable = 1;
            E.Wind.GustDur = 2;  E.Wind.GustAmp = [3 0 0];
            r0 = t_SYS.simRun(t_SYS.si().setVariable('Mission', M));  % 先确定悬停起始时刻
            t3 = r0.t(find(r0.mode == 3, 1));
            E.Wind.GustT0 = t3 + 10;
            r = t_SYS.simRun(t_SYS.si().setVariable('Mission', M).setVariable('Env', E));
            w = r.t >= t3 + 5 & r.t <= t3 + 20;
            tc.verifyLessThan(max(hypot(r.xe(w,1), r.xe(w,2))), 0.5, '阵风下悬停位置偏差超限');
            w2 = r.t >= E.Wind.GustT0 + E.Wind.GustDur + 3 & r.t <= t3 + 20;
            tc.verifyLessThan(max(hypot(r.xe(w2,1), r.xe(w2,2))), 0.1, '阵风后 3 s 未恢复到 0.1 m 内');
        end

        function SYS_06_ModelMismatch(tc)
            Q = tc.P.Quad;  Q.Mass = 1.2*Q.Mass;  Q.J = 1.2*Q.J;     % 只改被控对象，飞控名义模型不变
            r = t_SYS.simRun(t_SYS.si().setVariable('Quad', Q));
            tc.verifyTrue(any(r.mode == 6), '模型失配下任务未完成');
            sel = (r.wp == 1) & (r.mode == 3);
            tc.verifyLessThan(abs(r.xe(find(sel, 1, 'last'), 3) + 5), 0.1, '失配下悬停高度稳态误差超限');
            tc.verifyLessThan(max(r.tilt(sel)), 5, '失配下悬停存在明显姿态振荡');
        end

        function SYS_07_NumericHealth(tc)
            r = tc.Base;
            tc.verifyTrue(all(isfinite(r.xe(:))) && all(isfinite(r.eul(:))), '存在 NaN 或 Inf');
            tic;  sim(t_SYS.si());  tw = toc;                         % 已编译后的运行速度
            tc.verifyGreaterThan(tc.P.Sim_T / tw, 5, sprintf('仿真速度 %.1f 倍实时，低于 5 倍', tc.P.Sim_T/tw));
        end

        function SYS_09_Repeatability(tc)
            r2 = t_SYS.simRun(t_SYS.si());
            tc.verifyEqual(r2.xe, tc.Base.xe, '两次运行结果不一致');
        end
    end

    methods (Static, Access = private)
        function s = si()
            % 批量验收关闭三维航迹显示（可视化不影响闭环，见 t_VIZ）
            s = Simulink.SimulationInput('QuadX_Flight_Sim').setVariable('Viz_Enable', 0);
        end

        function r = simRun(s)
            out = sim(s);
            QS = out.get('QuadState_s');  CM = out.get('FCSCmd_s');
            r.t = QS.Xe.Time;  n = numel(r.t);
            g2 = @(ts) reshape(ts.Data, n, []);
            r.xe = g2(QS.Xe);  r.ve = g2(QS.Ve);  r.eul = g2(QS.Euler)*180/pi;  r.gc = g2(QS.GndContact);
            r.mode = g2(CM.MisCmd.Mode);  r.wp = g2(CM.MisCmd.WpIdx);
            r.tilt = acosd(cosd(r.eul(:,1)).*cosd(r.eul(:,2)));
        end

        function [tr, os, ess] = stepMetrics(t, y, yRef)
            % 上升时间（10%-90%）、超调（相对阶跃幅值）、稳态误差（末 0.3 s 均值，度）
            y0 = y(1);  A = yRef - y0;
            t10 = t(find((y - y0)/A >= 0.1, 1));  t90 = t(find((y - y0)/A >= 0.9, 1));
            if isempty(t90), tr = inf; else, tr = t90 - t10; end
            os  = max(0, (max((y - y0)/A) - 1));
            ess = abs(mean(y(t >= t(end) - 0.3)) - yRef);
        end
    end
end
