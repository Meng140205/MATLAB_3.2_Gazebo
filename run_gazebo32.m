function report=run_gazebo32(duration,domain,baseline,outDir)
% Windows MATLAB R2023b：Gazebo 是唯一被控对象，每拍反馈来自同一个物理快照。
% run_gazebo32(0,0) 只校验初态；run_gazebo32(.1,0) 五拍；默认 20 s。
if nargin<1, duration=20; end
if nargin<2, domain=0; end
here=fileparts(mfilename('fullpath'));
if nargin<3 || isempty(baseline)
    baseline=fullfile(fileparts(fileparts(here)),'3.2[MPC修改]');
end
if nargin<4, outDir=fullfile(here,'results'); end
validateattributes(duration,{'numeric'},{'scalar','real','finite','nonnegative'});
dt=.02; steps=round(duration/dt);
assert(abs(steps*dt-duration)<1e-9,'仿真时长须为 0.02 s 的整数倍');
assert(isfile(fullfile(baseline,'+dualarm','eulerStep.m')),'请用第三个参数指定 3.2 MATLAB 工程目录');
oldPath=path; restorePath=onCleanup(@()path(oldPath)); %#ok<NASGU>
addpath(baseline,'-begin');
assert(strcmpi(which('dualarm.linearStage'),fullfile(baseline,'+dualarm','linearStage.m')), ...
    '当前目录中的同名旧包遮蔽了 3.2；请 cd 到本文件目录后重试');
c.dt=dt; c.N=5; c.iq=[1:6 13:18]; c.iv=[7:12 19:24];
urdf=fullfile(baseline,'model_data','dualarm_effort.urdf');
finger=[.0215 .0215];
c.arms={dualarm.loadArm(urdf,'left',finger),dualarm.loadArm(urdf,'right',finger)};
[c.payload,T0,q0,c.grasp,c.tipToRod]=dualarm.squarePlateSetup(c.arms,.15);
c.lower=[c.arms{1}.lower;c.arms{2}.lower]; c.upper=[c.arms{1}.upper;c.arms{2}.upper];
c.limits=[c.arms{1}.effort;c.arms{2}.effort];
c.Q=1000*ones(12,1); c.R=.01*ones(12,1);
c.qpOptions=optimoptions('quadprog','Algorithm','interior-point-convex', ...
    'Display','off','ConstraintTolerance',1e-8,'MaxIterations',500);
traj=struct('mode','anchored','rod0',T0,'duration',60,'phaseEnd',1);
node=ros2node('matlab_plate32',domain);
sub=ros2subscriber(node,'/plate32/state','std_msgs/Float64MultiArray','Reliability','reliable','Depth',1);
pub=ros2publisher(node,'/plate32/command','std_msgs/Float64MultiArray','Reliability','reliable','Depth',1);
[msg,ok]=receive(sub,25);
assert(ok,'25 s 内未收到 Gazebo 状态，请核对域号、网卡和插件启动日志');
st=unpack(msg,c); session=st.session;
assert(st.k==0 && abs(st.t)<1e-8,'此次世界已经步进过，请重启本实验的 Gazebo 再运行');
assert(norm(st.X(c.iq)-q0,inf)<1e-6 && norm(st.X(c.iv),inf)<1e-6,'Gazebo 初始关节状态不符');
assert(norm(st.T(1:3,4)-T0(1:3,4))<1e-6 && ...
    norm(dualarm.rotLog(st.T(1:3,1:3)*T0(1:3,1:3)'))<1e-6 && norm(st.twist)<1e-6,'Gazebo 方板初态不符');
[F,b,~,previous]=dualarm.jointDynamics(c,st.X);
assert(norm(F*previous+b,inf)<1e-7 && all(abs(previous)<=c.limits),'等分负载静态力矩检查失败');
Ubar=repmat(previous,1,c.N);
if steps==0
    report=struct('initialStateVerified',true,'session',session,'initialTorque_Nm',previous);
    return
end
if ~isfolder(outDir), mkdir(outDir); end
file=fullfile(outDir,['plate32_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.mat']);
% 快照：行与协议字段一一对应，实际板位姿独立于双臂 FK。
states=nan(52,steps+1); states(:,1)=st.raw;
xyzRef=nan(3,steps+1); xyzRef(:,1)=T0(1:3,4);
posError=nan(1,steps+1); angleError=posError;
posError(1)=norm(st.T(1:3,4)-T0(1:3,4));
angleError(1)=norm(dualarm.rotLog(st.T(1:3,1:3)*T0(1:3,1:3)'));
torques=nan(12,steps); timing=nan(3,steps); violation=nan(1,steps);
oneStepError=nan(2,steps); predictedClosure=nan(4,steps); measuredClosure=nan(4,steps);
% 关节限位、关节步长、关节速度、板平移、板转角、线速、角速、力矩、力矩步长。
actualViolation=nan(9,steps);
last=0; reason='';
try
    for k=1:steps
        clock=tic;
        refs=zeros(12,c.N+1);
        for j=0:c.N
            [Td,v]=dualarm.planarPose(traj,st.t+j*dt);
            refs(:,j+1)=dualarm.poseOutput(Td,v,T0(1:3,1:3));
        end
        sol=dualarm.solveJointMPC(c,st.X,Ubar,previous,refs,st.T(1:3,1:3));
        u=sol.U(:,1);
        assert(all(abs(u)<=c.limits+1e-6) && norm(u-previous,inf)<=18*dt+1e-6,'力矩超限');
        controlTime=toc(clock);
        predicted=dualarm.eulerStep(c,st.X,u);
        [~,predT]=dualarm.jointOutput(c,predicted,st.T(1:3,1:3));
        clock=tic;
        next=exchange(pub,sub,c,session,k,u);
        roundTrip=toc(clock);
        assert(abs(next.t-k*dt)<1e-8 && norm(next.raw(41:52)-u,inf)<1e-8,'仿真时间或施加力矩回执不符');
        [Td,~]=dualarm.planarPose(traj,next.t);
        states(:,k+1)=next.raw; xyzRef(:,k+1)=Td(1:3,4);
        posError(k+1)=norm(next.T(1:3,4)-Td(1:3,4));
        angleError(k+1)=norm(dualarm.rotLog(next.T(1:3,1:3)*Td(1:3,1:3)'));
        oneStepError(:,k)=[norm(predT(1:3,4)-next.T(1:3,4)); ...
            norm(dualarm.rotLog(predT(1:3,1:3)*next.T(1:3,1:3)'))];
        predictedClosure(:,k)=dualarm.closureMetric(c,predicted);
        measuredClosure(:,k)=dualarm.closureMetric(c,next.X);
        q=next.X(c.iq); dR=dualarm.rotLog(next.T(1:3,1:3)*st.T(1:3,1:3)');
        actualViolation(:,k)=max(0,[max([c.lower+.01-q;q-c.upper+.01]);norm(q-st.X(c.iq),inf)-.15; ...
            norm(next.X(c.iv),inf)-.20;norm(next.T(1:3,4)-st.T(1:3,4),inf)-.03;norm(dR,inf)-.10; ...
            norm(next.twist(1:3),inf)-.05;norm(next.twist(4:6),inf)-.10;max(abs(u)-c.limits);norm(u-previous,inf)-.36]);
        torques(:,k)=u; timing(:,k)=[sol.solveTime;controlTime;roundTrip]; violation(k)=sol.violation;
        Ubar=[sol.U(:,2:end),sol.U(:,end)]; previous=u; st=next; last=k;
        if k==1 || mod(k,100)==0, fprintf('Step %d/%d, t %.2f s, error %.4f mm\n',k,steps,st.t,1000*posError(k+1)); end
    end
catch exception
    reason=getReport(exception,'basic','hyperlinks','off');
end
i=1:last+1; j=1:last;
log=struct('state',states(:,i),'xyzReference',xyzRef(:,i),'positionError_m',posError(i), ...
    'angleError_rad',angleError(i),'torque',torques(:,j),'timing_s',timing(:,j), ...
    'qpViolation',violation(j),'actualViolation',actualViolation(:,j),'oneStepError',oneStepError(:,j), ...
    'predictedClosure',predictedClosure(:,j),'measuredClosure',measuredClosure(:,j));
report=struct('completed',last==steps,'steps',last,'simulated_s',st.t,'stopReason',reason, ...
    'peakXYZ_mm',1000*max(posError(i)),'rmsXYZ_mm',1000*sqrt(mean(posError(i).^2)), ...
    'peakAngle_deg',rad2deg(max(angleError(i))),'finalXYZError_mm',1000*posError(last+1), ...
    'peakActualViolation',max([zeros(9,1),actualViolation(:,j)],[],2),'file',file);
save(file,'log','report','domain','session','q0','T0');
if ~report.completed, warning('Plate32:Stopped','已保存 %d 拍，%s',last,reason); end
end

function next=exchange(pub,sub,c,session,k,u)
% 在等待下一序号时允许重发同一包；插件只接受当前序号加一。
cmd=ros2message(pub); cmd.data=[session;k;u];
deadline=tic; lastSend=-inf;
while toc(deadline)<12
    if toc(deadline)-lastSend>.8, send(pub,cmd); lastSend=toc(deadline); end
    [msg,ok]=receive(sub,.5);
    if ~ok, continue; end
    next=unpack(msg,c);
    assert(next.session==session && next.k<=k,'Gazebo 会话或序号发生变化');
    if next.k==k, return; end
end
error('Plate32:Timeout','未收到第 %d 拍确认；查看 Gazebo 终端并重启世界再试',k);
end

function st=unpack(msg,c)
v=double(msg.data(:));
assert(numel(v)==52 && all(isfinite(v)),'状态长度或数值异常');
st.raw=v; st.session=v(1); st.k=v(2); st.t=v(3);
st.X=zeros(24,1); st.X(c.iq)=v(4:15); st.X(c.iv)=v(16:27);
st.T=eye(4); st.T(1:3,4)=v(28:30);
st.T(1:3,1:3)=dualarm.quatToRot(v([32 33 34 31])); % ROS 包内为 wxyz
st.twist=v(35:40);
end
