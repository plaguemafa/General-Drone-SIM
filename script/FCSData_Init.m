%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                           飞控与任务参数
% ---------------------------------------------------------------------
%  飞控增益按加速度量纲给出，经飞控名义模型 FCS.Model 换算为推力与力矩；
%  名义模型默认复制被控对象参数，更换机型时随 Quad 自动更新。
%  鲁棒性测试只改 Quad、不改 FCS.Model，即可模拟模型失配。
%  依赖 Sample_time、Quad、Env，由 QuadX_Flight_Sim_Init.m 调用；不使用 clear。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
%%
FCS = struct();

%% 各回路采样周期
FCS.Ts.Rate    = Sample_time;               % 角速率环、控制分配周期 s（500 Hz）
FCS.Ts.Att     = 0.004;                     % 姿态环周期 s（250 Hz）
FCS.Ts.Pos     = 0.02;                      % 位置/速度环周期 s（50 Hz）
FCS.Ts.Mission = 0.02;                      % 任务规划周期 s（50 Hz）

%% 飞控名义模型
FCS.Model.Mass    = Quad.Mass;              % 名义质量 kg
FCS.Model.J       = Quad.J;                 % 名义惯量 kg*m^2
FCS.Model.g       = Env.g;                  % 重力加速度 m/s^2
FCS.Model.Ct      = Quad.Rotor.Ct;          % 推力系数 N/(rad/s)^2
FCS.Model.Cm      = Quad.Rotor.Cm;          % 反扭矩系数 N*m/(rad/s)^2
FCS.Model.Cr      = Quad.Motor.Cr;          % 油门 -> 稳态转速斜率 rad/s
FCS.Model.Wb      = Quad.Motor.Wb;          % 油门 -> 稳态转速截距 rad/s
FCS.Model.MaxThr  = Quad.Motor.MaxThr;      % 油门上限
FCS.Model.IdleThr = 0.08;                   % 解锁怠速油门（须高于最小油门截止 0.05）
FCS.Model.KRho    = 1;                      % 飞控假设的密度修正系数（不感知密度变化）
FCS.Model.ArmPos  = Quad.Arm.Pos;           % 桨毂位置 3x4 m
FCS.Model.Dir     = Quad.Arm.Dir;           % 转向系数 1x4

%% 控制分配：单桨推力 Tr(4) -> [总推力 T; 滚转 L; 俯仰 M; 偏航 N]
tmp_km = FCS.Model.Cm / FCS.Model.Ct;       % 反扭与推力比 m
FCS.Mix.B    = [ ones(1,4);                 % T = sum(Tr)
                -FCS.Model.ArmPos(2,:);     % L = -y*Tr
                 FCS.Model.ArmPos(1,:);     % M =  x*Tr
                -FCS.Model.Dir * tmp_km];   % N = -d*km*Tr
FCS.Mix.Binv = inv(FCS.Mix.B);              % 分配矩阵（各行正交，可直接求逆）
FCS.Mix.Tmin = FCS.Model.Ct * (FCS.Model.Cr*FCS.Model.IdleThr + FCS.Model.Wb)^2; % 单桨推力下限 N
FCS.Mix.Tmax = FCS.Model.Ct * (FCS.Model.Cr*FCS.Model.MaxThr  + FCS.Model.Wb)^2; % 单桨推力上限 N

%% 角速率环：输出期望角加速度 rad/s^2，乘名义惯量得力矩设定
FCS.Rate.Kp     = [15, 15, 5];              % 比例 1/s（滚转 俯仰 偏航）
FCS.Rate.Ki     = [20, 20, 3];              % 积分 1/s^2
FCS.Rate.Kd     = [0.75, 0.75, 0];          % 微分（作用于测量值）
FCS.Rate.DLpfHz = 40;                       % 微分低通截止频率 Hz
FCS.Rate.IntLim = [30, 30, 10];             % 积分限幅 rad/s^2
FCS.Rate.GyroFF = 1;                        % 陀螺耦合前馈 1:开 0:关

%% 姿态环：四元数比例律，倾转优先
FCS.Att.KpRP    = 5.0;                      % 滚转/俯仰比例 1/s
FCS.Att.KpYaw   = 2.8;                      % 偏航比例 1/s
FCS.Att.RateMax = [220, 220, 120]*pi/180;   % 角速率设定限幅 rad/s

%% 位置环与速度环：输出期望加速度 m/s^2，乘名义质量得推力设定
FCS.Pos.Kp       = [0.95, 0.95, 1.0];       % 位置比例 1/s（北 东 地）
FCS.Pos.VelMaxXY = 5.0;                     % 水平速度限幅 m/s
FCS.Pos.VelUp    = 3.0;                     % 上升速度限幅 m/s
FCS.Pos.VelDown  = 1.5;                     % 下降速度限幅 m/s
FCS.Vel.Kp       = [2.2, 2.2, 4.0];         % 速度比例 1/s（水平由初值 1.8 调至 2.2，提高阵风后恢复速度，见 SYS-05）
FCS.Vel.Ki       = [0.4, 0.4, 2.0];         % 速度积分 1/s^2
FCS.Vel.Kd       = [0.2, 0.2, 0.0];         % 速度微分（作用于测量值）
FCS.Vel.DLpfHz   = 5;                       % 速度微分低通截止频率 Hz
FCS.Vel.AccMaxXY = 5.0;                     % 水平加速度限幅 m/s^2
FCS.Vel.IntLimXY = 5.0;                     % 水平积分限幅 m/s^2
FCS.Vel.IntLimZ  = Env.g;                   % 垂向积分限幅 m/s^2
FCS.Vel.TiltMax  = 35*pi/180;               % 最大倾角 rad
FCS.Thr.Min      = 0.08 * 4*FCS.Mix.Tmax;   % 总推力下限 N
FCS.Thr.Max      = 0.90 * 4*FCS.Mix.Tmax;   % 总推力上限 N

%% 着陆检测
FCS.Land.VzDet = 0.15;                      % 垂向速度门限 m/s
FCS.Land.DzDet = 0.30;                      % 设定点低于实际位置的门限 m
FCS.Land.TDet  = 1.0;                       % 条件持续时间 s

%% 任务
Mission = struct();
Mission.Type       = 1;                     % 任务类型 1:航点任务 2:姿态阶跃测试
Mission.T_Arm      = 1.0;                   % 解锁时刻 s
Mission.T_Spool    = 1.0;                   % 怠速时长 s
Mission.TakeoffAlt = 5.0;                   % 起飞高度 m
Mission.V_Takeoff  = 1.0;                   % 起飞爬升速度 m/s
Mission.V_Cruise   = 2.0;                   % 航段速度 m/s
Mission.V_Land     = 0.6;                   % 降落速度 m/s
Mission.YawRate    = 45*pi/180;             % 航向设定变化率限幅 rad/s
Mission.AccRadius  = 0.5;                   % 航点接受半径 m
Mission.HoldZTol   = 0.15;                  % 起飞完成判定：高度误差 m
Mission.HoldVzTol  = 0.2;                   % 起飞完成判定：垂向速度 m/s
Mission.HoldTime   = 1.0;                   % 起飞完成判定：持续时间 s
% 航点表：[北 N(m)  东 E(m)  地 D(m)  航向(deg)  悬停时间(s)]
Mission.WP = [ 0,  0, -5,   0, 2;
              10,  0, -5,   0, 2;
              10, 10, -5,  90, 2;
               0, 10, -5, 180, 2;
               0,  0, -5, 270, 2];
% 姿态阶跃测试序列：[持续时间(s)  滚转(deg)  俯仰(deg)  航向增量(deg)]
Mission.AttTest = [1.5, 10,  0,  0;
                   1.5,  0,  0,  0;
                   1.5,  0, 10,  0;
                   1.5,  0,  0,  0;
                   3.0,  0,  0, 30];
Mission.AttTestPosHold = 3.0;               % 姿态测试结束后定点悬停时间 s

clear tmp_km
