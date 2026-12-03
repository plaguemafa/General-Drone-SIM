%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                        被控对象（机体与动力）参数
% ---------------------------------------------------------------------
%  参数来源：Reference_Data\Muti\1.MultiModelCtrl\MulticopterNoCtrl_init.m
%  （本工程旋翼机参数输入），逐项映射见 md\01_总体工程任务书.md 5.2 节，
%  行尾“←”后为参考工作区变量名。起落架与外形尺寸为本工程补充的假设值
%  （待确认项 R5、R6）。
%  由 QuadX_Flight_Sim_Init.m 调用；本脚本不使用 clear。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
%%
Quad = struct();

%% 质量与转动惯量
Quad.Mass = 1.2;                                % 整机质量 kg                       ← ModelParam_uavMass
Quad.J    = [0.00905, 0,       0;               % 整机转动惯量 kg*m^2（实测）       ← ModelParam_uavJ
             0,       0.00905, 0;
             0,       0,       0.00847];

%% X 布局几何（PX4 四旋翼 X 型电机编号：M1 右前、M2 左后、M3 左前、M4 右后）
Quad.Arm.R   = 0.128;                           % 机臂长度（质心至电机轴）m         ← ModelParam_uavR
Quad.Arm.Ang = [pi/4, pi/4+pi, pi/4+3*pi/2, pi/4+pi/2]; % 电机方位角 rad，自机头 x 轴向右 y 轴量取 ← uavType=3 方位角表
Quad.Arm.Dir = [-1, -1, 1, 1];                  % 转向系数 -1:俯视逆时针 1:俯视顺时针 ← uavType=3 转向表
Quad.Arm.Pos = Quad.Arm.R * [cos(Quad.Arm.Ang); sin(Quad.Arm.Ang); zeros(1,4)]; % 桨毂位置 3x4 m（机体系）

%% 电机模型
Quad.Motor.Num    = 4;                          % 电机数                            ← ModelParam_uavMotNumbs
Quad.Motor.Cr     = 2932;                       % 油门 -> 稳态转速斜率 rad/s        ← ModelParam_motorCr
Quad.Motor.Wb     = 0.0;                        % 油门 -> 稳态转速截距 rad/s        ← ModelParam_motorWb
Quad.Motor.T      = 0.05;                       % 电机一阶时间常数 s                ← ModelParam_motorT
Quad.Motor.Jm     = 8.0e-6;                     % 电机与螺旋桨转动惯量 kg*m^2       ← ModelParam_motorJm
Quad.Motor.MinThr = 0.05;                       % 最小油门截止（低于此值电机停转）  ← ModelParam_motorMinThr
Quad.Motor.MaxThr = 0.95;                       % 油门饱和上限                      ← 参考模型 Signal_Saturation 上限

%% 旋翼气动
Quad.Rotor.Ct         = 8.88e-7;                % 推力系数 N/(rad/s)^2              ← ModelParam_rotorCt
Quad.Rotor.Cm         = 8.20e-9;                % 反扭矩系数 N*m/(rad/s)^2          ← ModelParam_rotorCm
Quad.Rotor.RhoCorr    = 1;                      % 推力、反扭矩按密度比修正 1:开 0:关
Quad.Rotor.GyroEnable = 1;                      % 陀螺力矩与转子加速反扭矩 1:计入 0:不计
Quad.Rotor.RhoRef     = 1.225;                  % 推力系数标定密度 kg/m^3（主初始化中改为原点海拔 ISA 密度）

%% 机体气动
Quad.Aero.Cd    = 0.055;                        % 平动阻力系数 N/(m/s)^2            ← ModelParam_uavCd
Quad.Aero.CCm   = [0.0035, 0.0039, 0.0034];     % 转动阻尼系数 N*m/(rad/s)^2        ← ModelParam_uavCCm
Quad.Aero.Dearo = 0.0;                          % 重心相对气动中心向下偏距 m        ← ModelParam_uavDearo

%% 起落架与地面接触（本工程补充，待确认项 R5）
Quad.Gear.Pos  = [0.10*[cos(Quad.Arm.Ang); sin(Quad.Arm.Ang)]; 0.06*ones(1,4)]; % 支脚位置 3x4 m（机体系，沿机臂方位）
Quad.Gear.K    = 1000;                          % 单脚法向刚度 N/m
Quad.Gear.C    = 25;                            % 单脚法向阻尼 N*s/m
Quad.Gear.Mu   = 0.5;                           % 切向摩擦系数
Quad.Gear.Veps = 0.05;                          % 摩擦正则化速度 m/s

%% 外形尺寸（仅用于占位外形与三维显示，不参与动力学；待确认项 R6）
Quad.Geom.Body        = [0.10, 0.06, 0.035];    % 机身 长 宽 高 m
Quad.Geom.ArmWidth    = 0.012;                  % 机臂宽 m
Quad.Geom.ArmThick    = 0.006;                  % 机臂厚 m
Quad.Geom.MotorRadius = 0.014;                  % 电机半径 m
Quad.Geom.MotorHeight = 0.018;                  % 电机高 m
Quad.Geom.PropRadius  = 0.0635;                 % 螺旋桨半径 m（按 5 英寸假设）
Quad.Geom.PropThick   = 0.003;                  % 桨盘显示厚度 m
Quad.Geom.PropZ       = -0.025;                 % 桨盘中心 z 坐标 m（机体系，负值在质心上方）
