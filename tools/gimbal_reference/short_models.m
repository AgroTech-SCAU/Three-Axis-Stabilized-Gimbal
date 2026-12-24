% 三轴开源工程原生模型离线复核，在独立输出目录中执行
sdir = fullfile(getenv('GIMBAL_THESIS'), 'src');
addpath(fullfile(sdir, 'scripts'), fullfile(sdir, 'models'), fullfile(sdir, 'data'));
set(groot, 'defaultFigureVisible', 'off');
calculate_I_matrix
T = 0.01;
load(fullfile(sdir, 'data', 'disturbances', '1.mat'), 'Orientation')
timeseries_creation
session = load(fullfile(sdir, 'data', 'mpc_sessions', 'MPCDesignerSession_020220.mat'));
mpc1 = session.MPCDesignerSession.AppData.Controllers(1).MPC;
fprintf("MPC Ts %.4f P %d M %d\n",mpc1.Ts,mpc1.PredictionHorizon,mpc1.ControlHorizon)
% 采用原模型 2 s 时长，仅用于检查计算链路，完整长记录另用作者的 GimbalSim 复现
rows = table;
for mdl = ["MPC","PID","LQR"]
    fprintf("START %s\n",mdl)
    try
        load_system(char(mdl));
        disp(get_param(char(mdl),'StopTime'))
        tic
        answ = sim(char(mdl),'StopTime','2','ReturnWorkspaceOutputs','on','SimulationMode','normal','TimeOut',100);
        fprintf("RUN %s %.2fs\n",mdl,toc)
        finish = answ.tout(end);
        assert(finish >= 2 - 1e-6)
        values = [max(answ.yaw_MSE.Data) max(answ.pitch_MSE.Data) max(answ.roll_MSE.Data) max(answ.total_current.Data)];
        fprintf("RESULT %s t=%.6g Jy=%.10g Jp=%.10g Jr=%.10g charge_As=%.10g\n",mdl,finish,values)
        rows = [rows; table(mdl,finish,values(1),values(2),values(3),values(4),...
            'VariableNames',{'controller','t','yaw_J','pitch_J','roll_J','charge_As'})];
        writetable(rows,'native.csv');
        close_system(char(mdl),0);
    catch err
        disp(getReport(err,'extended','hyperlinks','off'))
    end
end
assert(height(rows)==3)
