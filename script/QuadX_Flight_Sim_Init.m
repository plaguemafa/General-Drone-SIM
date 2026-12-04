%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                              主初始化脚本
% ---------------------------------------------------------------------
%  依次定义：仿真控制 -> 被控对象参数（QuadData_Init）-> 环境 -> 初始状态
%            -> 导航传感器 -> 飞控与任务参数（FCSData_Init）-> 可视化 -> 总线
%  本脚本不使用 clear，可在测试脚本与模型 InitFcn 回调中直接调用，不会清除
%  调用方变量（规避模板初始化脚本的同类问题）。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
%%
% close all;
% clc;
% clear all;

tmp_root = fileparts(fileparts(mfilename('fullpath')));    % 工程根目录

%% 仿真控制（沿用模板平铺变量名）
Sim_T       = 60;          % 仿真时长 s
Sample_time = 0.002;       % 基础步长 s（被控对象积分步长、角速率环周期）
Log_Ts      = 0.01;        % 记录周期 s
Viz_Enable  = 1;           % 三维可视化变体开关 1:开（三维航迹显示）0:关（批量测试时关闭以提速）

%% 被控对象参数
QuadData_Init

%% 环境
Env = struct();
Env.g          = 9.81;                      % 重力加速度 m/s^2       ← 参考模型 Gravity1
Env.Rho0       = 1.225;                     % 海平面 ISA 密度 kg/m^3
Env.Alt0       = 50;                        % 原点海拔 m（向上为正） ← ModelParam_envAltitude = -50
Env.LatLon0    = [40.1540302, 116.2593683]; % 原点纬度、经度 deg（预留）← ModelParam_GPSLatLong
Env.GroundZ    = 0;                         % 地面 z 坐标 m（NED）
Env.Wind.Const      = [0, 0, 0];            % 常值风 m/s（NED）
Env.Wind.GustEnable = 0;                    % 1-cos 阵风 1:开 0:关
Env.Wind.GustT0     = 20;                   % 阵风起始时刻 s
Env.Wind.GustDur    = 2;                    % 阵风持续时间 s
Env.Wind.GustAmp    = [3, 0, 0];            % 阵风幅值 m/s（NED）

% 推力系数标定密度取原点海拔处 ISA 密度，使起飞点处密度修正系数为 1
Quad.Rotor.RhoRef = Env.Rho0 * (1 - 2.25577e-5*Env.Alt0)^4.25588;

%% 初始状态（起飞于地面，按起落架静压缩量取静平衡高度）
tmp_defl = Quad.Mass*Env.g / (4*Quad.Gear.K);   % 单脚静压缩量 m
Init = struct();
Init.Pos    = [0, 0, -(Quad.Gear.Pos(3,1) - tmp_defl)]; % 初始位置 m（NED）
Init.Vb     = [0, 0, 0];                    % 初始机体速度 m/s       ← ModelInit_VelB
Init.Euler  = [0, 0, 0];                    % 初始姿态 rad [滚转 俯仰 偏航]
Init.Rate   = [0, 0, 0];                    % 初始角速度 rad/s       ← ModelInit_RateB
Init.MotorW = 0;                            % 初始电机转速 rad/s     ← ModelInit_RPM（实为 rad/s）
tmp_h = Init.Euler/2;                       % 初始四元数（ZYX 欧拉角半角公式，体->地，标量在前）
Init.Quat = [cos(tmp_h(1))*cos(tmp_h(2))*cos(tmp_h(3)) + sin(tmp_h(1))*sin(tmp_h(2))*sin(tmp_h(3));
             sin(tmp_h(1))*cos(tmp_h(2))*cos(tmp_h(3)) - cos(tmp_h(1))*sin(tmp_h(2))*sin(tmp_h(3));
             cos(tmp_h(1))*sin(tmp_h(2))*cos(tmp_h(3)) + sin(tmp_h(1))*cos(tmp_h(2))*sin(tmp_h(3));
             cos(tmp_h(1))*cos(tmp_h(2))*sin(tmp_h(3)) - sin(tmp_h(1))*sin(tmp_h(2))*cos(tmp_h(3))];

%% 导航传感器（真值 + 等效误差；误差量级为假设值，待确认项 R7）
Sensor = struct();
Sensor.NoiseEnable = 1;                     % 噪声总开关 1:开 0:关
Sensor.Seed        = 2026;                  % 随机数基础种子（固定种子保证可复现）
Sensor.Ts.Imu      = Sample_time;           % 陀螺、加速度计更新周期 s
Sensor.Ts.Att      = 0.004;                 % 姿态解算更新周期 s
Sensor.Ts.Pos      = 0.02;                  % 位置、速度更新周期 s
Sensor.Gyro.Sigma  = 0.003*[1, 1, 1];       % 陀螺噪声标准差 rad/s
Sensor.Gyro.Bias   = [0, 0, 0];             % 陀螺零偏 rad/s
Sensor.Acc.Sigma   = 0.05*[1, 1, 1];        % 加速度计噪声标准差 m/s^2
Sensor.Acc.Bias    = [0, 0, 0];             % 加速度计零偏 m/s^2
Sensor.Att.Sigma   = 0.1*pi/180*[1, 1, 1];  % 姿态误差标准差 rad
Sensor.Pos.Sigma   = [0.01, 0.01, 0.02];    % 位置误差标准差 m
Sensor.Vel.Sigma   = 0.02*[1, 1, 1];        % 速度误差标准差 m/s

%% 飞控与任务参数
FCSData_Init

%% 三维可视化（STP 外形文件由外部补充，路径相对工程根目录）
Viz = struct();
Viz.FrameFile     = fullfile(tmp_root, 'modules', 'QuadX_Frame.stp'); % 机架外形
Viz.PropFile      = fullfile(tmp_root, 'modules', 'QuadX_Prop.stp');  % 螺旋桨外形（可选）
Viz.StpAlignR     = eye(3);                 % STP 坐标到机体 FRD 的对齐旋转矩阵
Viz.StpAlignT     = [0, 0, 0];              % STP 坐标到机体 FRD 的对齐平移 m
Viz.PropSpinScale = 0.02;                   % 桨叶显示转速比例
Viz.FilterTau     = 0.005;                  % 运动输入二阶滤波时间常数 s
Viz.Path.Ts         = 0.05;                 % 三维航迹显示刷新周期 s
Viz.Path.PointEvery = 0.2;                  % 航迹点时间间隔 s（点的疏密反映速度）

%% 总线定义
QuadStateBus = localMakeBus('四旋翼真值状态（PLANT -> NAV / VIZ / LOG）', { ...
    'Xe',         3, 'm',       '位置 NED'; ...
    'Ve',         3, 'm/s',     '地速 NED'; ...
    'Vb',         3, 'm/s',     '机体速度 FRD'; ...
    'Euler',      3, 'rad',     '欧拉角 [滚转 俯仰 偏航]'; ...
    'Quat',       4, '',        '四元数 体->地，标量在前'; ...
    'wb',         3, 'rad/s',   '机体角速度 [p q r]'; ...
    'dwb',        3, 'rad/s^2', '机体角加速度'; ...
    'Ab',         3, 'm/s^2',   '6DOF 输出的机体加速度'; ...
    'Fs_b',       3, 'm/s^2',   '比力（加速度计理想量）'; ...
    'Va_b',       3, 'm/s',     '相对空气速度 FRD'; ...
    'Alt',        1, 'm',       '海拔高度'; ...
    'Rho',        1, 'kg/m^3',  '大气密度'; ...
    'MotorW',     4, 'rad/s',   '电机转速'; ...
    'RotorT',     4, 'N',       '单桨推力'; ...
    'F_b',        3, 'N',       '合外力 FRD（含重力）'; ...
    'M_b',        3, 'N*m',     '合外力矩 FRD'; ...
    'GndContact', 1, '',        '着地支脚数'; ...
    't',          1, 's',       '仿真时间'});

NavBus = localMakeBus('导航输出（NAV -> FCS / LOG）', { ...
    'Pos',   3, 'm',     '位置 NED（20 ms）'; ...
    'Vel',   3, 'm/s',   '速度 NED（20 ms）'; ...
    'Euler', 3, 'rad',   '欧拉角（4 ms）'; ...
    'Quat',  4, '',      '四元数 体->地（4 ms）'; ...
    'Rate',  3, 'rad/s', '陀螺角速率 FRD（2 ms）'; ...
    'Acc',   3, 'm/s^2', '加速度计比力 FRD（2 ms）'});

% 飞控指令链（参照 PX4 消息链）：任务 -> 姿态设定 -> 角速率设定 -> 力矩设定 -> 执行器
% 各级总线同时携带飞行模式、总推力与本级误差量，替代模板的 12 路编号调试量
MisCmdBus = localMakeBus('F1 任务规划输出（F1 -> F2）', { ...
    'Mode',       1, '',      '飞行模式 0-6'; ...
    'Pos_sp',     3, 'm',     '位置设定 NED'; ...
    'Vel_ff',     3, 'm/s',   '速度前馈 NED'; ...
    'Yaw_sp',     1, 'rad',   '航向设定'; ...
    'YawRate_ff', 1, 'rad/s', '偏航角速率前馈'; ...
    'Att_test',   3, 'rad',   '姿态测试指令 [滚转 俯仰 航向增量]'; ...
    'WpIdx',      1, '',      '当前航点序号'; ...
    'PosErr',     1, 'm',     '位置误差模长'});

AttCmdBus = localMakeBus('F2 姿态设定（F2 -> F3）', { ...
    'Mode',       1, '',      '飞行模式'; ...
    'q_sp',       4, '',      '姿态设定四元数 体->地'; ...
    'T_sp',       1, 'N',     '总推力设定'; ...
    'YawRate_ff', 1, 'rad/s', '偏航角速率前馈'});

RateCmdBus = localMakeBus('F3 角速率设定（F3 -> F4）', { ...
    'Mode',    1, '',      '飞行模式'; ...
    'Rate_sp', 3, 'rad/s', '角速率设定 FRD'; ...
    'T_sp',    1, 'N',     '总推力设定'; ...
    'e_q',     3, 'rad',   '姿态误差'});

CtrlCmdBus = localMakeBus('F4 力矩设定（F4 -> F5）', { ...
    'Mode',   1, '',      '飞行模式'; ...
    'Tau_sp', 3, 'N*m',   '力矩设定 FRD'; ...
    'T_sp',   1, 'N',     '总推力设定'; ...
    'e_w',    3, 'rad/s', '角速率误差'});

ActCmdBus = localMakeBus('F5 执行器指令（F5 -> PLANT / LOG）', { ...
    'u',        4, '',  '电机油门 [0,1]'; ...
    'T_r',      4, 'N', '单桨推力分配结果'; ...
    'SatFlag',  1, '',  '分配饱和标志（1:滚俯缩放 2:总推力移位 4:偏航削减，按位）'; ...
    'YawScale', 1, '',  '偏航力矩保留系数 [0,1]'});

FCSCmdBus = localMakeBus('飞控指令汇总（FCS -> LOG）', { ...
    'MisCmd',  'Bus: MisCmdBus',  '', '任务规划输出'; ...
    'AttCmd',  'Bus: AttCmdBus',  '', '姿态设定'; ...
    'RateCmd', 'Bus: RateCmdBus', '', '角速率设定'; ...
    'CtrlCmd', 'Bus: CtrlCmdBus', '', '力矩设定'; ...
    'ActCmd',  'Bus: ActCmdBus',  '', '执行器指令'});

clear tmp_root tmp_defl tmp_h

%% 运行方式
% open_system('QuadX_Flight_Sim');
% out = sim('QuadX_Flight_Sim');

%% ---------------------------- 本地函数 ----------------------------
function bus = localMakeBus(desc, defs)
% 由 {名称, 维度, 单位, 说明} 元胞表生成 Simulink.Bus 对象。
% 维度为数值时元素为 double 列向量；维度为 'Bus: xxx' 字符串时元素为嵌套总线。
    elems = Simulink.BusElement.empty(0, 1);
    for k = 1:size(defs, 1)
        e = Simulink.BusElement;
        e.Name = defs{k, 1};
        if ischar(defs{k, 2})
            e.DataType   = defs{k, 2};
            e.Dimensions = 1;
        else
            e.DataType   = 'double';
            e.Dimensions = defs{k, 2};
            e.Unit       = defs{k, 3};
        end
        e.Description = defs{k, 4};
        elems(end+1, 1) = e; %#ok<AGROW>
    end
    bus = Simulink.Bus;
    bus.Description = desc;
    bus.Elements    = elems;
end
