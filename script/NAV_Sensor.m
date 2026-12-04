%
% =====================================================================
%
%            ------通用X布局四旋翼高保真飞行仿真模型--------
%                N1 导航传感器等效模型 NAV_Sensor
% ---------------------------------------------------------------------
%  以“真值 + 等效误差”代替状态估计（决策 D8）：
%    N1.1 陀螺、加速度计：每个基础周期（Sensor.Ts.Imu）更新，含零偏与白噪声；
%    N1.2 姿态解算：每 Sensor.Ts.Att 更新，欧拉角加噪声后生成四元数；
%    N1.3 位置、速度：每 Sensor.Ts.Pos 更新，其间保持。
%  本函数以 Sensor.Ts.Imu 周期调用，慢通道按调用计数分频保持（沿用模板多采样率
%  写法），使输出的 NavBus 具有统一采样周期，便于飞控以总线整体读取。
%  噪声由模型中固定种子的随机数块提供（标准正态），此处乘以标准差并受总开关控制。
%  原理见 md\02_任务模块计算原理.md N1。
% ---------------------------------------------------------------------
%                                               ——————opus 20261203
% =====================================================================
function Nav = NAV_Sensor(Xe, Ve, Euler, wb, Fs_b, n_g, n_a, n_att, n_p, n_v, Sensor) %#codegen
% 输入：Xe、Ve 位置速度真值 3x1（NED）；Euler 欧拉角真值 3x1 rad；wb 角速度真值 3x1 rad/s；
%       Fs_b 比力真值 3x1 m/s^2；n_* 各通道标准正态噪声 3x1；Sensor 传感器参数
% 输出：Nav 导航总线结构体（NavBus：Pos Vel Euler Quat Rate Acc）

    persistent k att_h quat_h pos_h vel_h
    if isempty(k)
        k = 0;                                  % 调用计数（第 1 次调用各通道同时更新）
        att_h  = zeros(3,1);
        quat_h = [1; 0; 0; 0];
        pos_h  = zeros(3,1);
        vel_h  = zeros(3,1);
    end

    kn    = double(Sensor.NoiseEnable ~= 0);    % 噪声总开关
    N_att = max(1, round(Sensor.Ts.Att / Sensor.Ts.Imu));
    N_pos = max(1, round(Sensor.Ts.Pos / Sensor.Ts.Imu));

    % N1.1 惯性测量（每拍更新）
    Rate = wb(:)   + Sensor.Gyro.Bias(:) + kn * Sensor.Gyro.Sigma(:) .* n_g(:);
    Acc  = Fs_b(:) + Sensor.Acc.Bias(:)  + kn * Sensor.Acc.Sigma(:)  .* n_a(:);

    % N1.2 姿态解算等效误差（每 N_att 拍更新）
    if mod(k, N_att) == 0
        att_h    = Euler(:) + kn * Sensor.Att.Sigma(:) .* n_att(:);
        att_h(3) = atan2(sin(att_h(3)), cos(att_h(3)));   % 航向回绕到 (-pi, pi]
        quat_h   = localEuler2Quat(att_h);
    end

    % N1.3 位置、速度等效误差（每 N_pos 拍更新）
    if mod(k, N_pos) == 0
        pos_h = Xe(:) + kn * Sensor.Pos.Sigma(:) .* n_p(:);
        vel_h = Ve(:) + kn * Sensor.Vel.Sigma(:) .* n_v(:);
    end

    k = k + 1;

    Nav = struct('Pos',   pos_h, ...
                 'Vel',   vel_h, ...
                 'Euler', att_h, ...
                 'Quat',  quat_h, ...
                 'Rate',  Rate, ...
                 'Acc',   Acc);
end

%% ---------------------------- 本地函数 ----------------------------
function q = localEuler2Quat(e)
% ZYX 欧拉角 -> 四元数（体->地，标量在前，q0 >= 0）
    h = e / 2;
    q = [cos(h(1))*cos(h(2))*cos(h(3)) + sin(h(1))*sin(h(2))*sin(h(3));
         sin(h(1))*cos(h(2))*cos(h(3)) - cos(h(1))*sin(h(2))*sin(h(3));
         cos(h(1))*sin(h(2))*cos(h(3)) + sin(h(1))*cos(h(2))*sin(h(3));
         cos(h(1))*cos(h(2))*sin(h(3)) - sin(h(1))*sin(h(2))*cos(h(3))];
    if q(1) < 0
        q = -q;
    end
end
