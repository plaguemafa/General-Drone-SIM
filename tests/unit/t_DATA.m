classdef t_DATA < matlab.unittest.TestCase
% t_DATA  数据层单元测试（UT-G3-01、UT-G4-01、UT-G5-01），判据见 md\04_验收节点.md 2.1 节。
%
%                                               ——————opus 20261203

    methods (Test)
        function UT_G3_01_InitNoClear(tc)
            % 预置哨兵变量后执行主初始化：变量齐全、哨兵保留（初始化不使用 clear）
            [ok, P] = t_DATA.runInitWithSentinel();
            tc.verifyTrue(ok, '主初始化清除了调用方变量');
            need = {'Sim_T','Sample_time','Log_Ts','Viz_Enable','Quad','Env','Init','Sensor','FCS','Mission','Viz', ...
                    'QuadStateBus','NavBus','MisCmdBus','AttCmdBus','RateCmdBus','CtrlCmdBus','ActCmdBus','FCSCmdBus'};
            for k = 1:numel(need)
                tc.verifyTrue(isfield(P, need{k}), ['缺少变量 ' need{k}]);
            end
            tc.verifySize(P.Quad.Arm.Pos, [3 4]);
            tc.verifySize(P.Init.Quat, [4 1]);
        end

        function UT_G4_01_BusDefinition(tc)
            P = QX_LoadParams();
            names = @(b) {b.Elements.Name};
            tc.verifyEqual(names(P.QuadStateBus), {'Xe','Ve','Vb','Euler','Quat','wb','dwb','Ab','Fs_b','Va_b', ...
                'Alt','Rho','MotorW','RotorT','F_b','M_b','GndContact','t'});
            tc.verifyEqual(names(P.NavBus), {'Pos','Vel','Euler','Quat','Rate','Acc'});
            tc.verifyEqual(names(P.FCSCmdBus), {'MisCmd','AttCmd','RateCmd','CtrlCmd','ActCmd'});
            dims = [P.QuadStateBus.Elements.Dimensions];
            tc.verifyEqual(dims, [3 3 3 3 4 3 3 3 3 3 1 1 4 4 3 3 1 1]);
        end

        function UT_G5_01_MutiConsistency(tc)
            % 在独立函数工作区执行 Muti 参考初始化脚本，逐项与本工程参数比较（零容差）
            P = QX_LoadParams();  R = t_DATA.runMutiInit();  Q = P.Quad;
            map = { 'ModelParam_uavMass',      Q.Mass;
                    'ModelParam_uavJ',         Q.J;
                    'ModelParam_uavMotNumbs',  Q.Motor.Num;
                    'ModelParam_motorMinThr',  Q.Motor.MinThr;
                    'ModelParam_motorCr',      Q.Motor.Cr;
                    'ModelParam_motorWb',      Q.Motor.Wb;
                    'ModelParam_motorT',       Q.Motor.T;
                    'ModelParam_motorJm',      Q.Motor.Jm;
                    'ModelParam_rotorCm',      Q.Rotor.Cm;
                    'ModelParam_rotorCt',      Q.Rotor.Ct;
                    'ModelParam_uavR',         Q.Arm.R;
                    'ModelParam_uavCd',        Q.Aero.Cd;
                    'ModelParam_uavCCm',       Q.Aero.CCm;
                    'ModelParam_uavDearo',     Q.Aero.Dearo;
                    'ModelInit_RPM',           P.Init.MotorW;
                    'ModelInit_VelB',          P.Init.Vb;
                    'ModelInit_RateB',         P.Init.Rate;
                    'ModelParam_GPSLatLong',   P.Env.LatLon0};
            for k = 1:size(map, 1)
                tc.verifyEqual(double(R.(map{k,1})), double(map{k,2}), ['参数不一致：' map{k,1}]);
            end
            tc.verifyEqual(-R.ModelParam_envAltitude, P.Env.Alt0, '原点海拔不一致');
        end
    end

    methods (Static, Access = private)
        function [ok, P] = runInitWithSentinel()
            sentinel_qx = 1; %#ok<NASGU>
            QuadX_Flight_Sim_Init;
            ok = exist('sentinel_qx', 'var') == 1;
            vars = who;  P = struct();
            for k = 1:numel(vars), P.(vars{k}) = eval(vars{k}); end
        end

        function R = runMutiInit()
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            mutiDir = fullfile(root, 'Reference_Data', 'Muti', '1.MultiModelCtrl');
            old = cd(mutiDir);  back = onCleanup(@() cd(old));
            run(fullfile(mutiDir, 'MulticopterNoCtrl_init.m'));
            vars = who('ModelParam_*', 'ModelInit_*');  R = struct();
            for k = 1:numel(vars), R.(vars{k}) = eval(vars{k}); end
        end
    end
end
