function wynik = test_dryf_imu(czas)
% TEST_DRYF_IMU  Dryf żyroskopu (rozdz. 9.2): robot stoi, zapis kursu z /imu/data i /odom.
%   test_dryf_imu()     5 minut
%   test_dryf_imu(600)  dowolny czas w sekundach
% Robot musi stać nieruchomo przez cały pomiar (nie uruchamiać modeli Simulinka).

if nargin < 1, czas = 300; end

wezel = ros2node("/test_dryf_imu");
sub_imu = ros2subscriber(wezel, "/imu/data", "sensor_msgs/Imu", "Reliability", "besteffort", "Depth", 1);
sub_odom = ros2subscriber(wezel, "/odom", "nav_msgs/Odometry", "Reliability", "besteffort", "Depth", 1);
while isempty(sub_imu.LatestMessage) || isempty(sub_odom.LatestMessage)
    pause(0.1);
end

k0_imu = kurs(sub_imu.LatestMessage.orientation);
k0_odom = kurs(sub_odom.LatestMessage.pose.pose.orientation);
dane = zeros(0, 3);                 % czas [s], zmiana kursu IMU [st.], zmiana kursu odometrii [st.]
fprintf("Pomiar %d s - robot ma stać.\n", czas);
t0 = tic;
while toc(t0) < czas
    k_imu = kurs(sub_imu.LatestMessage.orientation);
    k_odom = kurs(sub_odom.LatestMessage.pose.pose.orientation);
    dane(end+1, :) = [toc(t0), roznica(k_imu, k0_imu) * 180 / pi, roznica(k_odom, k0_odom) * 180 / pi]; %#ok<AGROW>
    pause(0.5);
end

wynik.t = dane(:, 1);
wynik.kurs_imu_st = dane(:, 2);
wynik.kurs_odom_st = dane(:, 3);
a = polyfit(wynik.t, wynik.kurs_imu_st, 1);
wynik.dryf_st_na_min = a(1) * 60;   % nachylenie prostej dopasowanej do kursu IMU
fprintf("Zmiana kursu IMU po %d s: %.2f st.\n", czas, wynik.kurs_imu_st(end));
fprintf("Dryf IMU: %.3f st./min\n", wynik.dryf_st_na_min);
fprintf("Zmiana kursu z odometrii: %.2f st.\n", wynik.kurs_odom_st(end));

nazwa = "test_dryf_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
save(nazwa + ".mat", "wynik");
figure("Name", nazwa);
plot(wynik.t / 60, wynik.kurs_imu_st, wynik.t / 60, wynik.kurs_odom_st);
grid on; xlabel("czas [min]"); ylabel("zmiana kursu [st.]");
legend("żyroskop (/imu/data)", "odometria kół (/odom)", "Location", "best");
saveas(gcf, nazwa + ".png");
end

function k = kurs(q)
k = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y^2 + q.z^2));
end

function d = roznica(a, b)
d = atan2(sin(a - b), cos(a - b));
end
