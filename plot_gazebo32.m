function plot_gazebo32(file)
% 从同一个 Gazebo 快照中取实际板质心、仿真时间和 MATLAB 参考值。
s=load(file,'log'); L=s.log; t=L.state(3,:);
figure('Name','3.2 Gazebo 方板搬运','Color','w');
tiledlayout(2,2);
nexttile; plot3(L.xyzReference(1,:),L.xyzReference(2,:),L.xyzReference(3,:),'--','LineWidth',1.5);
hold on; plot3(L.state(28,:),L.state(29,:),L.state(30,:)); grid on; axis equal
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)'); legend('参考','Gazebo 实测');
nexttile; plot(t,1000*(L.state(28:30,:)-L.xyzReference)'); grid on
xlabel('仿真时间 (s)'); ylabel('坐标误差 (mm)'); legend('x','y','z');
nexttile; plot(t,rad2deg(L.angleError_rad)); grid on
xlabel('仿真时间 (s)'); ylabel('姿态误差角 (deg)');
nexttile; stairs(t(1:end-1),L.torque'); grid on
xlabel('仿真时间 (s)'); ylabel('关节力矩 (N·m)');
end
