classdef t_VIZ < matlab.unittest.TestCase
% t_VIZ  三维航迹显示块测试：VIZ/VIZ_On/VIZ_FlightPath/FlightPath_3D
%   （MATLAB System 块，System object QuadX_FlightPathScope）。
%   以可视化开启、图窗不可见方式运行默认任务，核对显示内容与记录数据一致，
%   并检查可视化开关不影响闭环结果、重复仿真时图窗复用并清空。
%
%                                               ——————opus 20261204

    properties (Constant)
        Model = 'QuadX_Flight_Sim'
        Block = 'QuadX_Flight_Sim/VIZ/VIZ_On/VIZ_FlightPath/FlightPath_3D'
        Tag   = 'QuadX_FlightPathScope'
    end

    properties
        Out     % 可视化开启的默认任务仿真结果
        P
    end

    methods (TestClassSetup)
        function runSim(tc)
            evalin('base', 'QuadX_Flight_Sim_Init;');
            tc.P = QX_LoadParams();
            close(findall(0, 'Type', 'figure', 'Tag', tc.Tag));
            tc.Out = sim(tc.si(1));
        end
    end

    methods (TestClassTeardown)
        function closeFig(tc)
            close(findall(0, 'Type', 'figure', 'Tag', tc.Tag));
        end
    end

    methods (Test)
        function ContentAndPoints(tc)
            % 显示要素：位置设定航迹、航迹点、航点、起飞点、着陆点；
            % 不含地面底板、投影线、机头方向与飞机示意图
            ax = tc.axes();
            V  = tc.P.Viz.Path;
            tc.verifyEqual(ax.Legend.String, {'位置设定航迹', ...
                sprintf('航迹点（每 %g s，疏密反映速度）', V.PointEvery), '航点', '起飞点', '着陆点'});
            tc.verifyEmpty(findobj(ax, 'Type', 'hgtransform'), '不应绘制飞机示意图');
            tc.verifyEmpty(findobj(ax, 'Type', 'patch'), '不应绘制地面底板');
            tc.verifyEmpty(findobj(ax, '-regexp', 'Tag', 'QX_Proj|QX_Nose'), '不应绘制投影线与机头方向');

            QS  = tc.Out.get('QuadState_s');  t = QS.Xe.Time;  n = numel(t);
            enu = reshape(QS.Xe.Data, n, []) * [0 1 0; 1 0 0; 0 0 -1].';     % 显示坐标：东 北 高度

            % 航迹点：每 PointEvery 一个，与记录位置一致（疏密即反映速度）
            k = abs(t/V.PointEvery - round(t/V.PointEvery)) < 1e-6;
            [x, y, z] = getpoints(findobj(ax, 'Tag', 'QX_Points'));
            tc.verifyEqual([x(:) y(:) z(:)], enu(k, :), 'AbsTol', 1e-12, '航迹点与记录位置不符');

            % 航点（5 个）、起飞点在首个位置、着陆点在末位置
            wp = findobj(ax, 'Tag', 'QX_Waypoints');
            tc.verifyEqual([wp.XData(:) wp.YData(:) wp.ZData(:)], tc.P.Mission.WP(:,1:3) * [0 1 0; 1 0 0; 0 0 -1].', ...
                'AbsTol', 1e-12, '航点位置不符');
            s = findobj(ax, 'Tag', 'QX_Start');  e = findobj(ax, 'Tag', 'QX_End');
            tc.verifyEqual([s.XData s.YData s.ZData], enu(1,:), 'AbsTol', 1e-12, '起飞点位置不符');
            tc.verifyEqual([e.XData e.YData e.ZData], enu(end,:), 'AbsTol', 1e-12, '着陆点位置不符');

            % 位置设定航迹有数据，仿真结束后标题给出整段统计
            [xs, ~] = getpoints(findobj(ax, 'Tag', 'QX_Setpoint'));
            tc.verifyGreaterThan(nnz(isfinite(xs)), 0);
            tc.verifyTrue(contains(ax.Title.String{2}, '仿真结束'), '仿真结束后标题应给出整段统计');
        end

        function SwitchAndReuse(tc)
            % 可视化关闭时不创建图窗，且闭环结果与开启时完全一致
            close(findall(0, 'Type', 'figure', 'Tag', tc.Tag));
            off = sim(tc.si(0));
            tc.verifyEmpty(findall(0, 'Type', 'figure', 'Tag', tc.Tag), '可视化关闭时不应创建图窗');
            a = tc.Out.get('QuadState_s');  b = off.get('QuadState_s');
            tc.verifyEqual(b.Xe.Data, a.Xe.Data, '可视化开关改变了闭环结果');
            % 连续两次仿真：复用同一图窗，旧航迹清空
            sim(tc.si(1));  sim(tc.si(1));
            f = findall(0, 'Type', 'figure', 'Tag', tc.Tag);
            tc.verifyNumElements(f, 1, '应复用同一图窗');
            [x, ~] = getpoints(findobj(tc.axes(), 'Tag', 'QX_Points'));
            tc.verifyNumElements(x, round(tc.P.Sim_T / tc.P.Viz.Path.PointEvery) + 1, '再次仿真时应清空旧航迹');
        end
    end

    methods (Access = private)
        function s = si(tc, vizOn)
            s = Simulink.SimulationInput(tc.Model);
            s = s.setVariable('Viz_Enable', vizOn);
            s = s.setBlockParameter(tc.Block, 'Visible', 'off');
        end

        function ax = axes(tc)
            f  = findall(0, 'Type', 'figure', 'Tag', tc.Tag);
            ax = findobj(f(1), 'Tag', 'QX_PathAxes');
        end
    end
end
