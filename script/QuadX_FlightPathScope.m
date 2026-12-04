%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                V4 三维航迹显示 QuadX_FlightPathScope
% ---------------------------------------------------------------------
%  System object，由模型 VIZ/VIZ_On/VIZ_FlightPath 中的 MATLAB System 块以
%  解释执行方式调用（Viz_Enable = 1 时有效），仿真过程中实时绘制本地坐标系
%  三维航迹：
%    - 位置设定航迹：灰色实线（仅飞行段）；
%    - 航迹点：等时间间隔取点，点的疏密反映速度（越密越慢）；
%    - 航点（含编号与接受半径圈）、起飞点、着陆点。
%  坐标原点为起飞点地面（NED），显示轴为东、北、高度（右手系）。
%  仿真结束后图窗保留，标题给出时长、最大高度与水平航程；图窗按标签复用，
%  再次仿真时清空重绘并保持原视角。
% ---------------------------------------------------------------------
%                                               ——————opus 20261204
% =====================================================================
classdef QuadX_FlightPathScope < matlab.System

    properties (Nontunable)
        % 显示刷新周期（s）
        UpdatePeriod = 0.05
        % 航迹点时间间隔（s，取刷新周期的整数倍，点的疏密反映速度）
        PointEvery = 0.2
        % 航点表 [北 东 地 航向 悬停]（m、deg、s），含 NaN 的行不绘制
        Waypoints = NaN(1, 5)
        % 航点接受半径（m）
        AccRadius = 0.5
        % 显示图窗
        Visible (1, 1) logical = true
    end

    properties (Access = private)
        Ax                                  % 坐标区
        TitleH                              % 标题文本
        SpLine                              % 位置设定航迹
        PtLine                              % 航迹点
        StartMk                             % 起飞点
        EndMk                               % 着陆点（未着陆时为终点）
        Scale = 0.5                         % 标注偏移与高度余量 m
        Margin = 2                          % 坐标范围余量 m
        NPt = 4                             % 每 NPt 次刷新取一个航迹点
        Count = 0                           % 已刷新次数
        LastMode = 0                        % 上一拍飞行模式
        LastFly = false                     % 上一拍是否处于飞行段
        LastP = [0 0 0]                     % 上一拍显示坐标
        LastT = 0                           % 上一拍时间 s
        PathLen = 0                         % 水平航程 m
        MaxH = 0                            % 最大高度 m
    end

    properties (Constant, Access = private)
        FigTag    = 'QuadX_FlightPathScope'
        TitleText = '四旋翼三维航迹（本地坐标系）'
        T_ne      = [0 1 0; 1 0 0; 0 0 -1]             % NED -> 显示坐标（东 北 高度），行列式为 1
        ModeName  = {'上锁', '怠速', '起飞', '航点任务', '姿态测试', '降落', '着陆上锁'}
        SpColor   = [0.60 0.60 0.60]                   % 位置设定航迹：灰色
        PtColor   = [0.00 0.45 0.74]                   % 航迹点
    end

    methods
        function obj = QuadX_FlightPathScope(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function validatePropertiesImpl(obj)
            if ~(isscalar(obj.UpdatePeriod) && obj.UpdatePeriod > 0)
                error('QuadX:FlightPathScope:UpdatePeriod', '显示刷新周期须为正数');
            end
            if ~(isscalar(obj.PointEvery) && obj.PointEvery > 0)
                error('QuadX:FlightPathScope:PointEvery', '航迹点时间间隔须为正数');
            end
        end

        function setupImpl(obj)
            % 初始坐标范围：按起飞点与航点范围确定
            wp  = obj.wpDisplay();
            pts = [0 0 0; wp];
            lo = min(pts, [], 1);  hi = max(pts, [], 1);
            span = max([hi(1) - lo(1), hi(2) - lo(2), hi(3), 10]);
            obj.Scale  = 0.05*span;
            obj.Margin = 0.1*span + 1;
            obj.NPt    = max(1, round(obj.PointEvery / obj.UpdatePeriod));
            m  = obj.Margin;
            xl = [lo(1) - m, hi(1) + m];
            yl = [lo(2) - m, hi(2) + m];
            zl = [0, max(hi(3), 2)*1.15 + 2*obj.Scale];

            % 图窗：按标签复用，保持原视角
            vw  = [-40 28];
            fig = findall(0, 'Type', 'figure', 'Tag', obj.FigTag);
            if isempty(fig)
                fig = figure('Tag', obj.FigTag, 'Color', 'w', 'Position', [80 80 1150 760], ...
                             'NumberTitle', 'off', 'Visible', 'off');
            else
                fig = fig(1);
                ax0 = findobj(fig, 'Type', 'axes');
                if ~isempty(ax0), vw = ax0(1).View; end
                clf(fig);
            end
            fig.Name = obj.TitleText;
            fn = QuadX_FlightPathScope.chineseFont();
            ax = axes('Parent', fig, 'Tag', 'QX_PathAxes');
            if ~isempty(fn), ax.FontName = fn; end
            hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
            xlabel(ax, '东 E / m');  ylabel(ax, '北 N / m');  zlabel(ax, '高度 H / m');
            % 三轴范围全部显式设定后再取等比例，避免等比例收缩水平范围
            ax.XLim = xl;  ax.YLim = yl;  ax.ZLim = zl;
            daspect(ax, [1 1 1]);  view(ax, vw);
            obj.Ax = ax;
            obj.TitleH = title(ax, {obj.TitleText, '等待仿真数据'});

            % 位置设定航迹、航迹点
            obj.SpLine = animatedline(ax, 'Color', obj.SpColor, 'LineWidth', 1.5, ...
                'DisplayName', '位置设定航迹', 'Tag', 'QX_Setpoint');
            obj.PtLine = animatedline(ax, 'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', 3.5, ...
                'MarkerFaceColor', obj.PtColor, 'MarkerEdgeColor', obj.PtColor, ...
                'DisplayName', sprintf('航迹点（每 %g s，疏密反映速度）', obj.NPt*obj.UpdatePeriod), ...
                'Tag', 'QX_Points');

            % 航点、起飞点、着陆点
            obj.drawWaypoints(wp, fn);
            obj.StartMk = plot3(ax, NaN, NaN, NaN, '^', 'MarkerSize', 11, 'MarkerFaceColor', [0.2 0.7 0.2], ...
                'MarkerEdgeColor', 'k', 'DisplayName', '起飞点', 'Tag', 'QX_Start');
            obj.EndMk = plot3(ax, NaN, NaN, NaN, 's', 'MarkerSize', 11, 'MarkerFaceColor', [0.85 0.2 0.2], ...
                'MarkerEdgeColor', 'k', 'DisplayName', '终点', 'Tag', 'QX_End');
            lg = legend(ax, 'Location', 'northeastoutside', 'AutoUpdate', 'off');
            if ~isempty(fn), lg.FontName = fn; end

            fig.Visible = matlab.lang.OnOffSwitchState(obj.Visible);
            drawnow;
        end

        function resetImpl(obj)
            obj.Count = 0;  obj.LastMode = 0;  obj.LastFly = false;  obj.LastP = [0 0 0];
            obj.LastT = 0;  obj.PathLen = 0;  obj.MaxH = 0;
            if ~isempty(obj.Ax) && isgraphics(obj.Ax)
                clearpoints(obj.SpLine);
                clearpoints(obj.PtLine);
                set([obj.StartMk, obj.EndMk], 'XData', NaN, 'YData', NaN, 'ZData', NaN);
                obj.EndMk.DisplayName = '终点';
            end
        end

        function stepImpl(obj, t, Xe, Ve, ~, Mode, Pos_sp)
            % 第 4 个输入（姿态四元数）保留接口，当前显示不使用
            if isempty(obj.Ax) || ~isgraphics(obj.Ax)
                return;                                 % 图窗已被关闭：停止绘制，不影响仿真
            end
            p   = (obj.T_ne * Xe(:)).';
            md  = min(max(round(Mode), 0), 6);
            fly = md >= 2 && md <= 5;

            if obj.Count == 0
                set(obj.StartMk, 'XData', p(1), 'YData', p(2), 'ZData', p(3));
            end

            % 位置设定航迹：仅飞行段
            if fly
                s = (obj.T_ne * Pos_sp(:)).';
                addpoints(obj.SpLine, s(1), s(2), s(3));
            elseif obj.LastFly
                addpoints(obj.SpLine, NaN, NaN, NaN);
            end

            % 等时间间隔航迹点
            if mod(obj.Count, obj.NPt) == 0
                addpoints(obj.PtLine, p(1), p(2), p(3));
            end

            % 统计量、坐标范围、标题
            if obj.Count > 0
                obj.PathLen = obj.PathLen + norm(p(1:2) - obj.LastP(1:2));
            end
            obj.MaxH = max(obj.MaxH, p(3));
            obj.expandLimits(p);
            obj.TitleH.String = {obj.TitleText, sprintf('t = %.1f s    %s    高度 %.2f m    地速 %.2f m/s', ...
                t, obj.ModeName{md + 1}, p(3), norm(Ve(:)))};

            obj.LastMode = md;  obj.LastFly = fly;  obj.LastP = p;  obj.LastT = t;
            obj.Count = obj.Count + 1;
            drawnow limitrate
        end

        function releaseImpl(obj)
            % 仿真结束：标注着陆点（未着陆时为终点），标题给出整段统计
            if isempty(obj.Ax) || ~isgraphics(obj.Ax) || obj.Count == 0
                return;
            end
            set(obj.EndMk, 'XData', obj.LastP(1), 'YData', obj.LastP(2), 'ZData', obj.LastP(3));
            if obj.LastMode == 6
                obj.EndMk.DisplayName = '着陆点';
            end
            obj.TitleH.String = {obj.TitleText, sprintf('仿真结束：时长 %.1f s    最大高度 %.2f m    水平航程 %.1f m', ...
                obj.LastT, obj.MaxH, obj.PathLen)};
            drawnow;
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.UpdatePeriod);
        end

        function varargout = getInputNamesImpl(~)
            varargout = {'t', 'Xe', 'Ve', 'Quat', 'Mode', 'Pos_sp'};
        end

        function icon = getIconImpl(~)
            icon = {'三维航迹显示', '（本地坐标系）'};
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header(mfilename('class'), 'Title', '三维航迹显示（V4）', ...
                'Text', ['仿真过程中在本地坐标系（原点为起飞点地面，显示轴为东、北、高度）中实时绘制：', ...
                         '灰色位置设定航迹、等时间间隔航迹点（疏密反映速度）、航点、起飞点与着陆点；', ...
                         '仿真结束后图窗保留。']);
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';          % 含图形操作，只能解释执行
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end

    methods (Access = private)
        function wp = wpDisplay(obj)
            % 航点（NED）-> 显示坐标，忽略含 NaN 的占位行
            wp = zeros(0, 3);
            if ~isempty(obj.Waypoints)
                ok = all(isfinite(obj.Waypoints(:, 1:3)), 2);
                wp = obj.Waypoints(ok, 1:3) * obj.T_ne.';
            end
        end

        function drawWaypoints(obj, wp, fn)
            % 航点、编号（位置重合的航点合并标注）与接受半径圈
            if isempty(wp)
                return;
            end
            ax = obj.Ax;
            plot3(ax, wp(:,1), wp(:,2), wp(:,3), 'kp', 'MarkerSize', 13, ...
                'MarkerFaceColor', [1 0.84 0], 'DisplayName', '航点', 'Tag', 'QX_Waypoints');
            th = linspace(0, 2*pi, 60);
            done = false(size(wp, 1), 1);
            for k = 1:size(wp, 1)
                if done(k), continue; end
                same = find(vecnorm(wp - wp(k,:), 2, 2) < 1e-6);
                done(same) = true;
                text(ax, wp(k,1), wp(k,2), wp(k,3) + 2*obj.Scale, strjoin(compose('WP%d', same), '/'), ...
                    'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'FontName', fn);
                plot3(ax, wp(k,1) + obj.AccRadius*cos(th), wp(k,2) + obj.AccRadius*sin(th), ...
                    wp(k,3)*ones(size(th)), ':', 'Color', [0.8 0.6 0], 'HandleVisibility', 'off');
            end
        end

        function expandLimits(obj, p)
            % 航迹接近坐标范围边缘时外扩（留余量，避免逐拍微调）
            ax = obj.Ax;  m = obj.Margin;
            xl = ax.XLim;  yl = ax.YLim;  zl = ax.ZLim;
            nx = xl;  ny = yl;
            if p(1) < xl(1) + 0.25*m, nx(1) = p(1) - m; end
            if p(1) > xl(2) - 0.25*m, nx(2) = p(1) + m; end
            if p(2) < yl(1) + 0.25*m, ny(1) = p(2) - m; end
            if p(2) > yl(2) - 0.25*m, ny(2) = p(2) + m; end
            if ~isequal(nx, xl), ax.XLim = nx; end
            if ~isequal(ny, yl), ax.YLim = ny; end
            if p(3) > zl(2) - obj.Scale
                ax.ZLim = [0, p(3) + 2*obj.Scale];
            end
        end
    end

    methods (Static, Access = private)
        function fn = chineseFont()
            % 选取可用的中文字体。同一字体在不同系统语言下可能以中文名或英文名注册
            % （例如“微软雅黑”与 Microsoft YaHei UI），故两种写法都列入候选。
            % 始终返回非空字体名：全部候选都不可用时回退到当前默认字体，
            % 使调用方（text、legend 等不接受空字体名的属性）在任何机器上都能运行。
            cand = {'Microsoft YaHei', 'Microsoft YaHei UI', '微软雅黑', ...
                    'SimHei', '黑体', 'SimSun', '宋体', 'DengXian', '等线'};
            f = listfonts;
            for k = 1:numel(cand)
                if any(strcmpi(f, cand{k}))
                    fn = cand{k};
                    return;
                end
            end
            fn = get(groot, 'defaultAxesFontName');     % 无中文字体：中文可能显示为方块
        end
    end
end
