classdef t_NAV < matlab.unittest.TestCase
% t_NAV  导航传感器分系统单元测试（UT-N1-01、UT-N1-02），判据见 md\04_验收节点.md 2.3 节。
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
            clear NAV_Sensor
        end
    end

    methods (Test)
        function UT_N1_01_NoiseStatsAndRates(tc)
            S = tc.P.Sensor;  rng(7);  N = 30000;
            x = [1;2;-3];  v = [0.5;0;0];  e = [0.1;-0.05;0.3];  w = [0.2;0.1;-0.1];  f = [0;0;-9.81];
            R = zeros(N,3);  Pz = zeros(N,1);
            for k = 1:N
                nav = NAV_Sensor(x, v, e, w, f, randn(3,1), randn(3,1), randn(3,1), randn(3,1), randn(3,1), S);
                R(k,:) = nav.Rate.';  Pz(k) = nav.Pos(3);
            end
            tc.verifyEqual(std(R), S.Gyro.Sigma, 'RelTol', 0.10, '陀螺噪声标准差不符');
            nUpd = sum(abs(diff(Pz)) > 0) + 1;
            tc.verifyEqual(nUpd, ceil(N / round(S.Ts.Pos/S.Ts.Imu)), 'AbsTol', 1, '位置更新周期不符');
            % 噪声关闭：输出等于真值
            clear NAV_Sensor
            S.NoiseEnable = 0;
            nav = NAV_Sensor(x, v, e, w, f, randn(3,1), randn(3,1), randn(3,1), randn(3,1), randn(3,1), S);
            tc.verifyEqual([nav.Pos; nav.Vel; nav.Euler; nav.Rate; nav.Acc], [x; v; e; w; f], 'AbsTol', 1e-15);
        end

        function UT_N1_02_EulerToQuat(tc)
            S = tc.P.Sensor;  S.NoiseEnable = 0;  rng(3);  err = 0;
            for k = 1:500
                clear NAV_Sensor
                e = [(rand-0.5)*2.8; (rand-0.5)*1.4; (rand-0.5)*6.2];
                nav = NAV_Sensor(zeros(3,1), zeros(3,1), e, zeros(3,1), zeros(3,1), ...
                                 zeros(3,1), zeros(3,1), zeros(3,1), zeros(3,1), zeros(3,1), S);
                [~, ~, e2] = PLT_StateOut(nav.Quat, zeros(3,1));     % 与 P7.1 互为逆运算
                err = max(err, max(abs(e2 - e)));
            end
            tc.verifyLessThan(err, 1e-12, '导航四元数与状态输出欧拉角不一致');
        end
    end
end
