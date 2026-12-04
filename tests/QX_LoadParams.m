function P = QX_LoadParams()
% QX_LoadParams  在独立函数工作区执行主初始化，返回全部初始化变量组成的结构体。
%   P = QX_LoadParams() 不改动基础工作区，供单元测试直接调用计算函数时使用。
%   需要仿真的测试另行在基础工作区执行 QuadX_Flight_Sim_Init（模型参数取自基础工作区）。
%
%                                               ——————opus 20261203
    QuadX_Flight_Sim_Init;
    vars = who;
    P = struct();
    for k = 1:numel(vars)
        P.(vars{k}) = eval(vars{k});
    end
end
