classdef t_PLT < matlab.unittest.TestCase
% t_PLT  飞行器本体分系统单元测试（UT-P1 ~ UT-P7）
%   判据见 md\04_验收节点.md 2.2 节。函数实现的单元直接调用 script\ 下计算函数；
%   基本块实现的单元（P1 电机）将子系统内容复制到临时模型，以外部输入激励后仿真。
%
%                                               ——————opus 20261203

    properties
        P       % 初始化参数集合（QX_LoadParams）
    end

    methods (TestClassSetup)
        function loadParams(tc)
            tc.P = QX_LoadParams();
            evalin('base', 'QuadX_Flight_Sim_Init;');     % 仿真类测试使用基础工作区参数
            load_system('QuadX_Flight_Sim');
        end
    end

    methods (Test)
        %% ------------------------------ P1 电机 ------------------------------
        function UT_P1_01_MotorSteadyMap(tc)
            % 油门 0.6 / 0.04 / 1.2 的稳态转速：Cr*u、最小油门截止、饱和 0.95
            u = [0.6 0.04 1.2 0.6];
            [t, W] = tc.simMotor(@(tt) repmat(u, numel(tt), 1), 1.0);
            Cr = tc.P.Quad.Motor.Cr;
            expW = [Cr*0.6, 0, Cr*tc.P.Quad.Motor.MaxThr, Cr*0.6];
            tc.verifyEqual(W(end,:), expW, 'AbsTol', 1e-4, ...
                sprintf('稳态转速不符（t=%.2f s）', t(end)));
        end

        function UT_P1_02_MotorTimeConstant(tc)
            % 0 -> 0.6 阶跃后经过 T_m，转速达到稳态值的 63.2% ± 1%
            t0 = 0.1;  Tm = tc.P.Quad.Motor.T;
            [t, W] = tc.simMotor(@(tt) 0.6*double(tt >= t0)*ones(1,4), 0.5);
            k = find(t >= t0 + Tm - 1e-9, 1);
            ratio = W(k,1) / (tc.P.Quad.Motor.Cr*0.6);
            tc.verifyEqual(ratio, 1 - exp(-1), 'AbsTol', 0.01, '一阶时间常数不符');
        end

        %% ------------------------------ P2 旋翼 ------------------------------
        function UT_P2_01_HoverThrust(tc)
            Q = tc.P.Quad;  m = Q.Mass;  g = tc.P.Env.g;
            wh = sqrt(m*g/4/Q.Rotor.Ct) * ones(4,1);
            [F, M, T] = PLT_Rotor(wh, zeros(3,1), Q.Rotor.RhoRef, Q);
            tc.verifyEqual(-F(3), m*g, 'RelTol', 1e-3, '悬停总推力应等于重力');
            tc.verifyEqual(T, m*g/4*ones(4,1), 'RelTol', 1e-9);
            tc.verifyLessThan(max(abs(M)), 1e-12, '四桨同速时三轴力矩应为零');
        end

        function UT_P2_02_MomentSigns(tc)
            % 单桨增速时 L、M、N 符号：M1(-,+,+) M2(+,-,+) M3(+,+,-) M4(-,-,-)
            Q = tc.P.Quad;  wh = sqrt(Q.Mass*tc.P.Env.g/4/Q.Rotor.Ct);
            expSign = [-1  1  1;  1 -1  1;  1  1 -1; -1 -1 -1];
            for i = 1:4
                w = wh*ones(4,1);  w(i) = w(i) + 100;
                [~, M] = PLT_Rotor(w, zeros(3,1), Q.Rotor.RhoRef, Q);
                tc.verifyEqual(sign(M.'), expSign(i,:), sprintf('M%d 力矩符号不符', i));
            end
        end

        function UT_P2_03_GyroAndAccTorque(tc)
            % 陀螺力矩 = -w x h；转子加速反扭矩 = -Jm*sum(d*dw)；开关关闭时为零
            Q = tc.P.Quad;  w = [1800; 1700; 1900; 1600];  wb = [0.3; -0.2; 0.1];
            [~, M_on]  = PLT_Rotor(w, wb, Q.Rotor.RhoRef, Q);
            Q0 = Q;  Q0.Rotor.GyroEnable = 0;
            [~, M_off] = PLT_Rotor(w, wb, Q.Rotor.RhoRef, Q0);
            h = [0; 0; Q.Motor.Jm*sum(Q.Arm.Dir(:).*w)];
            tc.verifyEqual(M_on - M_off, -cross(wb, h), 'AbsTol', 1e-12);
            % 模型中 Rotor_AccTorque 增益块参数（由模型读取，保证测的是模型实际配置）
            G = evalin('base', get_param('QuadX_Flight_Sim/PLANT/PLT_Rotor/Rotor_AccTorque','Gain'));
            dw = [100; -50; 30; 80];
            tc.verifyEqual(G*dw, [0; 0; -Q.Motor.Jm*sum(Q.Arm.Dir(:).*dw)], 'AbsTol', 1e-15);
        end

        %% ------------------------------ P3 气动 ------------------------------
        function UT_P3_01_Aero(tc)
            Q = tc.P.Quad;  Q.Aero.Dearo = 0.02;  rho = Q.Rotor.RhoRef;
            Vb = [3; -2; 1];  wb = [0.5; -1; 2];  W = [1; 0; 0];  C = eye(3);
            [F, M, Va] = PLT_Aero(Vb, wb, C, W, rho, Q);
            Va_ref = Vb - W;
            F_ref = -Q.Aero.Cd * Va_ref .* abs(Va_ref);
            M_ref = [0.02*F_ref(2); -0.02*F_ref(1); 0] - Q.Aero.CCm(:).*wb.*abs(wb);
            tc.verifyEqual(Va, Va_ref, 'AbsTol', 1e-12);
            tc.verifyEqual(F, F_ref, 'AbsTol', 1e-12);
            tc.verifyEqual(M, M_ref, 'AbsTol', 1e-12);
            [F0, M0] = PLT_Aero(zeros(3,1), zeros(3,1), C, zeros(3,1), rho, Q);
            tc.verifyEqual([F0; M0], zeros(6,1));
        end

        %% ------------------------------ P4 环境 ------------------------------
        function UT_P4_01_Gravity(tc)
            Q = tc.P.Quad;  E = tc.P.Env;
            C = angle2dcm(0.7, -0.4, 1.1, 'ZYX');
            [~, ~, Fg] = PLT_Env(0, [0;0;0], C, Q, E);
            tc.verifyEqual(norm(Fg), Q.Mass*E.g, 'RelTol', 1e-12);
            [~, ~, Fg0] = PLT_Env(0, [0;0;0], eye(3), Q, E);
            tc.verifyEqual(Fg0, [0; 0; Q.Mass*E.g], 'AbsTol', 1e-12);
        end

        function UT_P4_02_ISA(tc)
            Q = tc.P.Quad;  E = tc.P.Env;  E.Alt0 = 0;
            h = [0 1000 11000];  ref = [1.2250 1.1117 0.3639];
            for k = 1:3
                rho = PLT_Env(0, [0; 0; -h(k)], eye(3), Q, E);
                tc.verifyEqual(rho, ref(k), 'RelTol', 1e-3, sprintf('海拔 %d m 密度不符', h(k)));
            end
        end

        function UT_P4_03_Gust(tc)
            Q = tc.P.Quad;  E = tc.P.Env;
            E.Wind.Const = [1 2 0];  E.Wind.GustEnable = 1;  E.Wind.GustT0 = 10;
            E.Wind.GustDur = 2;  E.Wind.GustAmp = [3 0 -1];
            [~, W1] = PLT_Env(9.9, [0;0;0], eye(3), Q, E);
            [~, W2] = PLT_Env(11,  [0;0;0], eye(3), Q, E);
            [~, W3] = PLT_Env(12.1,[0;0;0], eye(3), Q, E);
            tc.verifyEqual(W1, [1;2;0], 'AbsTol', 1e-12, '阵风窗口前应为常值风');
            tc.verifyEqual(W2, [4;2;-1], 'AbsTol', 1e-12, '窗口中点应达到峰值');
            tc.verifyEqual(W3, [1;2;0], 'AbsTol', 1e-12, '阵风窗口后应为常值风');
        end

        %% ------------------------------ P5 地面 ------------------------------
        function UT_P5_01_GroundNormal(tc)
            Q = tc.P.Quad;  E = tc.P.Env;  m = Q.Mass;  g = E.g;
            % 初始高度按静平衡设计：法向合力应等于重力
            [F, M, n] = PLT_Ground(tc.P.Init.Pos(:), zeros(3,1), eye(3), zeros(3,1), Q, E);
            tc.verifyEqual(-F(3), m*g, 'RelTol', 1e-2, '静平衡法向力应等于重力');
            tc.verifyEqual(n, 4);
            tc.verifyLessThan(max(abs(M)), 1e-12);
            % 离地：无接触力
            [F1, ~, n1] = PLT_Ground([0;0;-0.5], zeros(3,1), eye(3), zeros(3,1), Q, E);
            tc.verifyEqual([F1; n1], zeros(4,1));
            % 快速回弹（穿入很浅、向上速度大）：只推不拉
            [F2, ~] = PLT_Ground([0;0;-0.0599], [0;0;-2], eye(3), zeros(3,1), Q, E);
            tc.verifyGreaterThanOrEqual(-F2(3), 0, '地面不得产生拉力');
        end

        function UT_P5_02_GroundFriction(tc)
            Q = tc.P.Quad;  E = tc.P.Env;
            [F, ~] = PLT_Ground(tc.P.Init.Pos(:), [1; 0.5; 0], eye(3), zeros(3,1), Q, E);
            Ft = F(1:2);  Fn = -F(3);
            tc.verifyLessThan(dot(Ft, [1; 0.5]), 0, '摩擦力应与滑动方向相反');
            tc.verifyLessThanOrEqual(norm(Ft), Q.Gear.Mu*Fn*(1+1e-9), '摩擦力不得超过 mu*Fn');
        end

        %% ------------------------------ P6 运动方程 ------------------------------
        function UT_P6_01_EOMDynamics(tc)
            Q = tc.P.Quad;  m = Q.Mass;  g = tc.P.Env.g;
            [dVb, ~, ~, ~] = PLT_EOM([0;0;m*g], zeros(3,1), zeros(3,1), zeros(3,1), [1;0;0;0], Q);
            tc.verifyEqual(dVb, [0;0;g], 'AbsTol', 1e-12, '自由落体加速度应为 g');
            [~, dwb] = PLT_EOM(zeros(3,1), [0.01;0;0], zeros(3,1), zeros(3,1), [1;0;0;0], Q);
            tc.verifyEqual(dwb(1), 0.01/Q.J(1,1), 'RelTol', 1e-12, '纯滚转力矩角加速度不符');
            % 含科氏项与陀螺耦合项的一般工况
            Vb = [2;1;-1];  wb = [0.3;-0.5;0.8];  F = [1;-2;3];  Mm = [0.01;0.02;-0.01];
            [dVb, dwb] = PLT_EOM(F, Mm, Vb, wb, [1;0;0;0], Q);
            tc.verifyEqual(dVb, F/m - cross(wb, Vb), 'AbsTol', 1e-12);
            tc.verifyEqual(dwb, Q.J \ (Mm - cross(wb, Q.J*wb)), 'AbsTol', 1e-12);
        end

        function UT_P6_02_QuatKinematics(tc)
            Q = tc.P.Quad;
            [~, ~, dq] = PLT_EOM(zeros(3,1), zeros(3,1), zeros(3,1), [0;0;1], [1;0;0;0], Q);
            tc.verifyEqual(dq, [0;0;0;0.5], 'AbsTol', 1e-12, '四元数运动学不符');
            % 非单位四元数：归一化修正项使模长向 1 收敛
            q = [1.01;0;0;0];
            [~, ~, dq2] = PLT_EOM(zeros(3,1), zeros(3,1), zeros(3,1), zeros(3,1), q, Q);
            tc.verifyLessThan(q.'*dq2, 0, '模长大于 1 时导数应使模长减小');
            % 位置导数 = C_eb*Vb
            e = [0.2 -0.1 0.7];  qq = tc.eul2q(e);
            [~, ~, ~, dXe] = PLT_EOM(zeros(3,1), zeros(3,1), [3;0;0], zeros(3,1), qq, Q);
            Ceb = angle2dcm(e(3), e(2), e(1), 'ZYX').';
            tc.verifyEqual(dXe, Ceb*[3;0;0], 'AbsTol', 1e-12);
        end

        %% ------------------------------ P7 状态输出 ------------------------------
        function UT_P7_01_Kinematics(tc)
            rng(1);  err = 0;  qmin = 1;
            for k = 1:1000
                e = [(rand-0.5)*0.98*2*pi, (rand-0.5)*0.98*pi, (rand-0.5)*0.999*2*pi];
                q = tc.eul2q(e);
                [C_be, ~, Eu, Qn] = PLT_StateOut(q, [1;2;3]);
                Cref = angle2dcm(e(3), e(2), e(1), 'ZYX');
                err  = max([err; abs(Eu - e(:)); abs(C_be(:) - Cref(:))]);
                qmin = min(qmin, Qn(1));
            end
            tc.verifyLessThan(err, 1e-12, '四元数 -> 方向余弦/欧拉角往返误差超限');
            tc.verifyGreaterThanOrEqual(qmin, 0, '输出四元数标量部应非负');
        end

        function UT_P7_02_SpecificForce(tc)
            % 悬停：比力 = 非重力合力/质量 = [0 0 -g]
            Q = tc.P.Quad;  m = Q.Mass;  g = tc.P.Env.g;
            wh = sqrt(m*g/4/Q.Rotor.Ct) * ones(4,1);
            F_rot = PLT_Rotor(wh, zeros(3,1), Q.Rotor.RhoRef, Q);
            G = evalin('base', get_param('QuadX_Flight_Sim/PLANT/PLT_StateOut/Inv_Mass','Gain'));
            tc.verifyEqual(G*F_rot, [0;0;-g], 'AbsTol', 1e-6);
        end
    end

    methods (Access = private)
        function [t, W] = simMotor(~, uFun, Tend)
            % 将 PLT_Motor 子系统内容复制到临时模型，以零阶保持外部输入激励后仿真
            tm = 'ut_PLT_Motor_tmp';
            if bdIsLoaded(tm), close_system(tm, 0); end
            new_system(tm);
            cleanup = onCleanup(@() close_system(tm, 0));
            Simulink.SubSystem.copyContentsToBlockDiagram('QuadX_Flight_Sim/PLANT/PLT_Motor', tm);
            set_param([tm '/u'], 'PortDimensions', '4');
            set_param(tm, 'SolverType','Fixed-step', 'Solver','ode4', 'FixedStep','Sample_time', ...
                'StopTime', num2str(Tend));
            tt = (0:evalin('base','Sample_time'):Tend)';
            ts = setinterpmethod(timeseries(uFun(tt), tt), 'zoh');
            ds = Simulink.SimulationData.Dataset;  ds = ds.addElement(ts, 'u');
            si = Simulink.SimulationInput(tm);  si = si.setExternalInput(ds);
            si = si.setModelParameter('SaveOutput','on', 'OutputSaveName','yout', 'SaveFormat','Dataset');
            so = sim(si);
            w = so.yout{1}.Values;
            t = w.Time;  W = reshape(w.Data, numel(t), []);
        end
    end

    methods (Static, Access = private)
        function q = eul2q(e)
            % ZYX 欧拉角 [滚转 俯仰 偏航] -> 四元数（体->地，标量在前）
            h = e(:) / 2;
            q = [cos(h(1))*cos(h(2))*cos(h(3)) + sin(h(1))*sin(h(2))*sin(h(3));
                 sin(h(1))*cos(h(2))*cos(h(3)) - cos(h(1))*sin(h(2))*sin(h(3));
                 cos(h(1))*sin(h(2))*cos(h(3)) + sin(h(1))*cos(h(2))*sin(h(3));
                 cos(h(1))*cos(h(2))*sin(h(3)) - sin(h(1))*sin(h(2))*cos(h(3))];
        end
    end
end
