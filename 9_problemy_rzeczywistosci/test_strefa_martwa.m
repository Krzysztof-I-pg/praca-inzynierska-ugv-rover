function wynik = test_strefa_martwa()
% TEST_STREFA_MARTWA  Strefa martwa silników (rozdz. 9.5): zwiększa zadaną prędkość
% od małych wartości, aż robot ruszy. Najpierw jazda na wprost, potem obrót w miejscu.
% Każda wartość jest zadawana przez CZAS s, potem robot stoi 1 s.
% Robot potrzebuje ok. 0,3 m wolnego miejsca przed sobą.

V_LISTA = 0.01:0.01:0.10;       % [m/s] kolejne prędkości liniowe
OMEGA_LISTA = 0.05:0.05:0.60;   % [rad/s] kolejne prędkości kątowe
CZAS = 2;                       % [s] czas zadawania jednej wartości
PROG_DROGI = 0.005;             % [m] ruch z odometrii, od którego robot "ruszył"
PROG_KATA = 1;                  % [st.] obrót z żyroskopu, od którego robot "ruszył"

wezel = ros2node("/test_strefa_martwa");
sub_odom = ros2subscriber(wezel, "/odom", "nav_msgs/Odometry", "Reliability", "besteffort", "Depth", 1);
sub_imu = ros2subscriber(wezel, "/imu/data", "sensor_msgs/Imu", "Reliability", "besteffort", "Depth", 1);
pub = ros2publisher(wezel, "/cmd_vel", "geometry_msgs/Twist");
while isempty(sub_odom.LatestMessage) || isempty(sub_imu.LatestMessage)
    pause(0.1);
end

wynik.v_min = NaN;
for v = V_LISTA
    [droga, ~] = jedz(pub, sub_odom, sub_imu, v, 0, CZAS);
    fprintf("v = %.2f m/s: droga %5.1f mm\n", v, 1000 * droga);
    if droga > PROG_DROGI
        wynik.v_min = v;
        break;
    end
end

wynik.omega_min = NaN;
for w = OMEGA_LISTA
    [~, kat] = jedz(pub, sub_odom, sub_imu, 0, w, CZAS);
    fprintf("omega = %.2f rad/s: obrót %5.1f st.\n", w, kat);
    if abs(kat) > PROG_KATA
        wynik.omega_min = w;
        break;
    end
end

fprintf("\nRobot rusza od: v = %.2f m/s, omega = %.2f rad/s\n", wynik.v_min, wynik.omega_min);
save("test_strefa_martwa_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".mat", "wynik");
end

function [droga, kat] = jedz(pub, sub_odom, sub_imu, v, w, czas)
% zadaje (v, w) przez czas sekund, zatrzymuje robota i zwraca drogę z odometrii [m] i obrót z IMU [st.]
p0 = sub_odom.LatestMessage.pose.pose.position;
k0 = kurs(sub_imu.LatestMessage.orientation);
cmd = ros2message(pub);
cmd.linear.x = v;
cmd.angular.z = w;
t0 = tic;
while toc(t0) < czas
    send(pub, cmd);
    pause(0.05);
end
send(pub, ros2message(pub));    % stop
pause(1);
p1 = sub_odom.LatestMessage.pose.pose.position;
droga = hypot(p1.x - p0.x, p1.y - p0.y);
kat = roznica(kurs(sub_imu.LatestMessage.orientation), k0) * 180 / pi;
end

function k = kurs(q)
k = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y^2 + q.z^2));
end

function d = roznica(a, b)
d = atan2(sin(a - b), cos(a - b));
end
