classdef t_FCS < matlab.unittest.TestCase
% t_FCS  飞控分系统单元测试（UT-F1 ~ UT-F5），判据见 md\04_验收节点.md 2.4 节。
%   各计算函数含 persistent 状态，每个测试前清除以保证独立。
%
%                                               ——————opus 20261203

    properties
        P
    end

    methods (TestClassSetup)
        function loadParams(tc)
            tc.P = QX_LoadParams();
        end
    end

    methods (TestMethodSetup)
        function clearState(~)
            clear FCS_Mission FCS_PosCtrl FCS_AttCtrl FCS_RateCtrl FCS_Mixer
        end
    end

    methods (Test)
        %% ------------------------------ F1 任务规划 ------------------------------
        function UT_F1_01_ModeSequence(tc)
            [T, M] = tc.runMission(80);
            seq = M([true; diff(M) ~= 0]).';
            tc.verifyEqual(seq, [0 1 2 3 5 6], '模式序列不符');
            Ms = tc.P.Mission;
            tc.verifyEqual(T(find(M == 1, 1)), Ms.T_Arm, 'AbsTol', 0.021, '解锁时刻不符');
            tc.verifyEqual(T(find(M == 2, 1)), Ms.T_Arm + Ms.T_Spool, 'AbsTol', 0.041, '起飞时刻不符');
        end

        function UT_F1_02_WaypointHold(tc)
            % 理想跟随时，每个航点停留不少于悬停时间；跟随偏离 1 m 时不切换航点
            [T, ~, W] = tc.runMission(80);
            for k = 2:size(tc.P.Mission.WP, 1)
                tSw = T(find(W >= k, 1));  tPrev = T(find(W >= k-1, 1));
                tc.verifyGreaterThanOrEqual(tSw - tPrev, tc.P.Mission.WP(k-1, 5) - 1e-9);
            end
            [~, ~, W2] = tc.runMission(40, [1.0; 0; 0]);
            tc.verifyEqual(max(W2), 1, '实际位置在接受半径外时不应切换航点');
        end

        function UT_F1_03_SetpointSmoothing(tc)
            [T, M, ~, PS, VF, YS, YR] = tc.runMission(80);
            dt = tc.P.FCS.Ts.Mission;  sel = (M == 3);
            spd = sqrt(sum(diff(PS).^2, 2)) / dt;
            tc.verifyLessThanOrEqual(max(spd(sel(2:end))), tc.P.Mission.V_Cruise + 1e-9, '设定点速度超限');
            tc.verifyLessThanOrEqual(max(abs(YR)), tc.P.Mission.YawRate + 1e-9, '航向变化率超限');
            dY = atan2(sin(diff(YS)), cos(diff(YS)));
            tc.verifyGreaterThanOrEqual(min(dY(sel(2:end))), -1e-9, '180 -> 270 度应沿最短方向正向转动');
            k = find(sel & sqrt(sum(VF.^2, 2)) > 0.1, 1);
            tc.verifyEqual(VF(k,:), (PS(k,:) - PS(k-1,:))/dt, 'AbsTol', 1e-9, '速度前馈应等于设定点变化率');
            tc.verifyTrue(any(T > 0));
        end

        function UT_F1_04_LandDetect(tc)
            [T, M] = tc.runMission(80);
            tLand = T(find(M == 5, 1));
            % 理想跟随从 5 m 以 V_Land 下降，触地后约 DzDet/V_Land + TDet 判定着陆
            tTouch = tLand + tc.P.Mission.TakeoffAlt / tc.P.Mission.V_Land;
            tDet   = T(find(M == 6, 1));
            tc.verifyGreaterThanOrEqual(tDet - tTouch, tc.P.FCS.Land.TDet - 0.05, '着陆判定过早');
            tc.verifyLessThanOrEqual(tDet - tTouch, tc.P.FCS.Land.TDet + 1.5, '着陆判定过晚');
        end

        %% ------------------------------ F2 位置控制 ------------------------------
        function UT_F2_01_Direction(tc)
            % 目标在北侧：期望俯仰为负（低头向前加速）；目标在东侧：期望滚转为正
            A = FCS_PosCtrl(tc.misCmd(3, [10;0;-5]), tc.nav([0;0;-5]), tc.P.FCS);
            e = tc.q2eul(A.q_sp);
            tc.verifyLessThan(e(2), 0);
            clear FCS_PosCtrl
            A = FCS_PosCtrl(tc.misCmd(3, [0;10;-5]), tc.nav([0;0;-5]), tc.P.FCS);
            e = tc.q2eul(A.q_sp);
            tc.verifyGreaterThan(e(1), 0);
        end

        function UT_F2_02_AntiWindup(tc)
            F = tc.P.FCS;  mg = F.Model.Mass*F.Model.g;
            for k = 1:250                                   % 5 s 大幅上升误差，推力顶在上限
                A = FCS_PosCtrl(tc.misCmd(3, [0;0;-50]), tc.nav([0;0;-5]), F);
            end
            tc.verifyEqual(A.T_sp, F.Thr.Max, 'AbsTol', 1e-9);
            A = FCS_PosCtrl(tc.misCmd(3, [0;0;-5]), tc.nav([0;0;-5]), F);
            tc.verifyLessThan(abs(A.T_sp - mg), 0.05*mg, '推力饱和期间垂向积分不应累积');
            FCS_PosCtrl(tc.misCmd(0, [0;0;-5]), tc.nav([0;0;-5]), F);    % 上锁清零
            A = FCS_PosCtrl(tc.misCmd(3, [0;0;-5]), tc.nav([0;0;-5]), F);
            tc.verifyEqual(A.T_sp, mg, 'RelTol', 1e-9, '上锁后积分应清零');
        end

        function UT_F2_03_ThrustAndTilt(tc)
            F = tc.P.FCS;
            A = FCS_PosCtrl(tc.misCmd(3, [0;0;-5]), tc.nav([0;0;-5]), F);
            tc.verifyEqual(A.T_sp, F.Model.Mass*F.Model.g, 'RelTol', 1e-12, '悬停推力应等于名义重力');
            clear FCS_PosCtrl
            A = FCS_PosCtrl(tc.misCmd(3, [100;100;-5]), tc.nav([0;0;-5]), F);
            e = tc.q2eul(A.q_sp);
            tilt = acos(cos(e(1))*cos(e(2)));
            tc.verifyLessThanOrEqual(tilt, F.Vel.TiltMax + 1e-9, '倾角超限');
        end

        function UT_F2_04_BodyzToQuat(tc)
            F = tc.P.FCS;  psi = 0.6;
            A = FCS_PosCtrl(tc.misCmd(3, [0;0;-5], psi), tc.nav([0;0;-5]), F);
            tc.verifyEqual(A.q_sp, [cos(psi/2); 0; 0; sin(psi/2)], 'AbsTol', 1e-12);
            e = tc.q2eul(A.q_sp);
            C = angle2dcm(e(3), e(2), e(1), 'ZYX');
            tc.verifyEqual(C*C.', eye(3), 'AbsTol', 1e-12);
        end

        %% ------------------------------ F3 姿态控制 ------------------------------
        function UT_F3_01_AttitudeError(tc)
            F = tc.P.FCS;
            R = FCS_AttCtrl(tc.attCmd(tc.eul2q([0.05 0 0])), tc.nav([0;0;-5]), F);
            tc.verifyEqual(R.e_q, [0.05; 0; 0], 'RelTol', 0.01, 'AbsTol', 1e-9);
            n2 = tc.nav([0;0;-5]);  n2.Quat = -n2.Quat;
            R2 = FCS_AttCtrl(tc.attCmd(tc.eul2q([0.05 0 0])), n2, F);
            tc.verifyEqual(R2.e_q, R.e_q, 'AbsTol', 1e-12, 'q 与 -q 应给出相同误差');
            R3 = FCS_AttCtrl(tc.attCmd(tc.eul2q([0 0 0.02])), tc.nav([0;0;-5]), F);
            tc.verifyEqual(R3.Rate_sp(3), F.Att.KpYaw*0.02, 'RelTol', 0.02, '偏航等效增益应为 KpYaw');
        end

        function UT_F3_02_RateLimit(tc)
            F = tc.P.FCS;
            R = FCS_AttCtrl(tc.attCmd(tc.eul2q([1.2 -1.0 2.5])), tc.nav([0;0;-5]), F);
            tc.verifyLessThanOrEqual(abs(R.Rate_sp), F.Att.RateMax(:) + 1e-12);
            R = FCS_AttCtrl(tc.attCmd(tc.eul2q([0.01 0 0])), tc.nav([0;0;-5]), F);
            tc.verifyEqual(R.Rate_sp, F.Att.KpRP*R.e_q, 'AbsTol', 1e-12);
        end

        %% ------------------------------ F4 角速率控制 ------------------------------
        function UT_F4_01_PID(tc)
            F = tc.P.FCS;  dt = F.Ts.Rate;
            C = FCS_RateCtrl(tc.rateCmd([0.1;0;0]), tc.nav([0;0;-5]), F);
            acc = F.Rate.Kp(1)*0.1 + F.Rate.Ki(1)*0.1*dt;
            tc.verifyEqual(C.Tau_sp, F.Model.J*[acc;0;0], 'AbsTol', 1e-12, '比例与积分项不符');
            n = tc.nav([0;0;-5]);  n.Rate = [0.2;0;0];          % 测量阶跃：微分项为负
            C2 = FCS_RateCtrl(tc.rateCmd([0.2;0;0]), n, F);
            tc.verifyLessThan(C2.Tau_sp(1), 0);
        end

        function UT_F4_02_IntegralLimitReset(tc)
            F = tc.P.FCS;
            for k = 1:5000
                C = FCS_RateCtrl(tc.rateCmd([1;0;0]), tc.nav([0;0;-5]), F);
            end
            tc.verifyEqual(C.Tau_sp(1), F.Model.J(1,1)*(F.Rate.Kp(1)*1 + F.Rate.IntLim(1)), 'RelTol', 1e-9);
            FCS_RateCtrl(tc.rateCmd([1;0;0], 0), tc.nav([0;0;-5]), F);
            C = FCS_RateCtrl(tc.rateCmd([0;0;0]), tc.nav([0;0;-5]), F);
            tc.verifyEqual(C.Tau_sp, zeros(3,1), 'AbsTol', 1e-12, '上锁后积分应清零');
        end

        function UT_F4_03_GyroFFAndMargin(tc)
            F = tc.P.FCS;  w = [0.5; -0.3; 1.0];
            n = tc.nav([0;0;-5]);  n.Rate = w;
            C = FCS_RateCtrl(tc.rateCmd(w), n, F);
            tc.verifyEqual(C.Tau_sp, cross(w, F.Model.J*w), 'AbsTol', 1e-12);
            % 稳定裕度：经惯量缩放后对象 1/(s(Tm s+1))，计入微分低通与 1.5 拍延迟
            s = tf('s');  Tm = tc.P.Quad.Motor.T;  Td = 1.5*F.Ts.Rate;  tf_ = 1/(2*pi*F.Rate.DLpfHz);
            for ax = 1:3
                Cs = F.Rate.Kp(ax) + F.Rate.Ki(ax)/s + F.Rate.Kd(ax)*s/(tf_*s + 1);
                L  = Cs / (s*(Tm*s + 1));  L.OutputDelay = Td;
                [Gm, Pm] = margin(L);
                tc.verifyGreaterThanOrEqual(Pm, 45, sprintf('轴 %d 相位裕度不足', ax));
                tc.verifyGreaterThanOrEqual(20*log10(Gm), 6, sprintf('轴 %d 幅值裕度不足', ax));
            end
        end

        %% ------------------------------ F5 控制分配 ------------------------------
        function UT_F5_01_HoverAllocation(tc)
            F = tc.P.FCS;
            tc.verifyEqual(F.Mix.B*F.Mix.Binv, eye(4), 'AbsTol', 1e-12);
            [u, A] = FCS_Mixer(tc.ctrlCmd(F.Model.Mass*F.Model.g, [0;0;0]), F);
            tc.verifyEqual(u, 0.6209*ones(4,1), 'AbsTol', 1e-3);
            tc.verifyEqual(A.SatFlag, 0);
        end

        function UT_F5_02_SaturationPriority(tc)
            F = tc.P.FCS;  mg = F.Model.Mass*F.Model.g;
            [~, A] = FCS_Mixer(tc.ctrlCmd(mg, [1.5; 0; 0]), F);     % 超出滚转能力
            tc.verifyGreaterThanOrEqual(A.T_r, F.Mix.Tmin - 1e-9);
            tc.verifyLessThanOrEqual(A.T_r, F.Mix.Tmax + 1e-9);
            tc.verifyTrue(bitand(A.SatFlag, 1) > 0, '滚转应按比例缩放');
            [~, A2] = FCS_Mixer(tc.ctrlCmd(mg, [0.8; 0; 0.2]), F);  % 滚转接近满额 + 偏航
            L2 = F.Mix.B(2,:)*A2.T_r;
            tc.verifyEqual(L2, 0.8, 'RelTol', 1e-6, '偏航应先于滚转被削减，滚转力矩保持');
            tc.verifyLessThan(A2.YawScale, 1);
        end

        function UT_F5_03_InverseAndGating(tc)
            F = tc.P.FCS;  Q = tc.P.Quad;
            [u, A] = FCS_Mixer(tc.ctrlCmd(10, [0.1; -0.05; 0.02]), F);
            w = Q.Motor.Cr*u + Q.Motor.Wb;
            tc.verifyEqual(Q.Rotor.Ct*w.^2, A.T_r, 'AbsTol', 1e-9, '推力->油门->推力往返不符');
            for m = [0 6]
                u0 = FCS_Mixer(tc.ctrlCmd(10, [0;0;0], m), F);
                tc.verifyEqual(u0, zeros(4,1));
            end
            u1 = FCS_Mixer(tc.ctrlCmd(10, [0;0;0], 1), F);
            tc.verifyEqual(u1, F.Model.IdleThr*ones(4,1));
        end
    end

    methods (Access = private)
        function [T, M, W, PS, VF, YS, YR] = runMission(tc, Tend, offset)
            % 理想跟随者：实际位置等于上一拍位置设定（航点模式下另加偏移），地面以下不可达
            if nargin < 3, offset = zeros(3,1); end
            clear FCS_Mission                       % 每次运行从上锁状态重新开始
            F = tc.P.FCS;  dt = F.Ts.Mission;  N = round(Tend/dt);
            pos = [0;0;-0.057];  vel = zeros(3,1);  yaw = 0;
            T = zeros(N,1);  M = T;  W = T;  PS = zeros(N,3);  VF = PS;  YS = T;  YR = T;
            for k = 1:N
                t = (k-1)*dt;
                n = tc.nav(pos);  n.Vel = vel;  n.Euler = [0;0;yaw];
                C = FCS_Mission(t, n, tc.P.Mission, F);
                T(k) = t;  M(k) = C.Mode;  W(k) = C.WpIdx;  PS(k,:) = C.Pos_sp.';
                VF(k,:) = C.Vel_ff.';  YS(k) = C.Yaw_sp;  YR(k) = C.YawRate_ff;
                newPos = C.Pos_sp + offset*(C.Mode == 3);
                newPos(3) = min(newPos(3), -0.057);
                vel = (newPos - pos)/dt;  pos = newPos;  yaw = C.Yaw_sp;
            end
        end

        function n = nav(~, pos)
            n = struct('Pos', pos(:), 'Vel', zeros(3,1), 'Euler', zeros(3,1), ...
                       'Quat', [1;0;0;0], 'Rate', zeros(3,1), 'Acc', [0;0;-9.81]);
        end

        function c = misCmd(~, mode, pos_sp, yaw)
            if nargin < 4, yaw = 0; end
            c = struct('Mode', mode, 'Pos_sp', pos_sp(:), 'Vel_ff', zeros(3,1), 'Yaw_sp', yaw, ...
                       'YawRate_ff', 0, 'Att_test', zeros(3,1), 'WpIdx', 1, 'PosErr', 0);
        end

        function c = attCmd(tc, q)
            c = struct('Mode', 3, 'q_sp', q(:), 'T_sp', tc.P.FCS.Model.Mass*tc.P.FCS.Model.g, 'YawRate_ff', 0);
        end

        function c = rateCmd(tc, w_sp, mode)
            if nargin < 3, mode = 3; end
            c = struct('Mode', mode, 'Rate_sp', w_sp(:), 'T_sp', tc.P.FCS.Model.Mass*tc.P.FCS.Model.g, 'e_q', zeros(3,1));
        end

        function c = ctrlCmd(~, T, tau, mode)
            if nargin < 4, mode = 3; end
            c = struct('Mode', mode, 'Tau_sp', tau(:), 'T_sp', T, 'e_w', zeros(3,1));
        end
    end

    methods (Static, Access = private)
        function q = eul2q(e)
            h = e(:)/2;
            q = [cos(h(1))*cos(h(2))*cos(h(3)) + sin(h(1))*sin(h(2))*sin(h(3));
                 sin(h(1))*cos(h(2))*cos(h(3)) - cos(h(1))*sin(h(2))*sin(h(3));
                 cos(h(1))*sin(h(2))*cos(h(3)) + sin(h(1))*cos(h(2))*sin(h(3));
                 cos(h(1))*cos(h(2))*sin(h(3)) - sin(h(1))*sin(h(2))*cos(h(3))];
        end

        function e = q2eul(q)
            [~, ~, e] = PLT_StateOut(q, zeros(3,1));
        end
    end
end
