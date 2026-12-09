function wynik = test_odom_imu(tryb, temat_imu)
% TEST_ODOM_IMU  Porównanie odometrii kół (/odom) i żyroskopu (/imu/data).
%
%   test_odom_imu("obrot")   obrót w miejscu, aż żyroskop pokaże KAT_CEL stopni
%   test_odom_imu("prosto")  jazda na wprost przez CZAS_JAZDY sekund
%   test_odom_imu("obrot", "/imu")  inny temat żyroskopu (model producenta w Gazebo)
%
% Działa tak samo z robotem i z symulatorem Gazebo (te same tematy ROS 2).
% Nie uruchamiać razem z modelami mapowania/nawigacji - oba wysyłają /cmd_vel.
% Ctrl+C w trakcie testu zatrzymuje robota (polecenie stop wysyła onCleanup).
% Wynik: struktura wynik, plik .mat i wykres .png w bieżącym folderze.

if nargin < 1, tryb = "obrot"; end
if nargin < 2, temat_imu = "/imu/data"; end
obrot = strcmp(tryb, "obrot");

% ---------------- parametry ----------------
TEMAT_ODOM = "/odom";
TEMAT_IMU  = temat_imu;     % robot i własny URDF: /imu/data, model producenta: /imu
TEMAT_CMD  = "/cmd_vel";
DOMENA     = [];            % [] = domyślna domena ROS 2 (jak w MATLAB-ie); albo numer
OMEGA      = 0.5;           % [rad/s] prędkość kątowa w trybie "obrot"
KAT_CEL    = 360;           % [st.] obrót mierzony żyroskopem, po którym robot staje
V          = 0.10;          % [m/s] prędkość liniowa w trybie "prosto"
CZAS_JAZDY = 10;            % [s] czas jazdy w trybie "prosto", liczony ze znaczników /odom (w Gazebo: czas symulacji)
CZAS_MAX   = 60;            % [s] limit czasu (w Gazebo obrót bywa dużo wolniejszy od zadanego)
CZAS_DOBIEGU = 1.5;         % [s] zapis po zatrzymaniu (robot jeszcze się dotacza)
DT         = 0.05;          % [s] okres pętli (20 Hz)

% ---------------- połączenie z ROS 2 ----------------
if isempty(DOMENA)
    wezel = ros2node("/test_odom_imu");
else
    wezel = ros2node("/test_odom_imu", DOMENA);
end
sub_odom = ros2subscriber(wezel, TEMAT_ODOM, "nav_msgs/Odometry", ...
    "Reliability", "besteffort", "Depth", 1);
sub_imu = ros2subscriber(wezel, TEMAT_IMU, "sensor_msgs/Imu", ...
    "Reliability", "besteffort", "Depth", 1);
pub_cmd = ros2publisher(wezel, TEMAT_CMD, "geometry_msgs/Twist");
cmd = ros2message(pub_cmd);     % polecenie ruchu
stop = ros2message(pub_cmd);    % same zera = stój

if obrot
    cmd.angular.z = OMEGA;
else
    cmd.linear.x = V;
end

% ---------------- czekanie na pierwsze wiadomości ----------------
t0 = tic;
while isempty(sub_odom.LatestMessage) || isempty(sub_imu.LatestMessage)
    if toc(t0) > 5
        error("Brak wiadomości z %s lub %s. Sprawdź połączenie i nazwy tematów.", ...
            TEMAT_ODOM, TEMAT_IMU);
    end
    pause(0.1);
end

[x0, y0, kurs_odom, czas_odom0] = odczyt_odom(sub_odom.LatestMessage);
kurs_imu = odczyt_imu(sub_imu.LatestMessage);
kat_odom = 0;                   % skumulowany obrót z odometrii [rad]
kat_imu = 0;                    % skumulowany obrót z żyroskopu [rad]
dane = zeros(0, 5);             % kolumny: czas zegara [s], kat_odom, kat_imu [rad], droga [m], czas /odom [s]

% ---------------- test ----------------
sprzatanie = onCleanup(@() send(pub_cmd, stop)); %#ok<NASGU>  % stop przy Ctrl+C
fprintf("Test ""%s"" - start.\n", tryb);
t0 = tic;
t_stop = Inf;                   % chwila wysłania polecenia stop
while true
    t = toc(t0);

    % odczyt czujników; kąt sumowany z przyrostów, więc przejście przez +-180 st. nie przeszkadza
    [x, y, k_odom, czas_odom] = odczyt_odom(sub_odom.LatestMessage);
    k_imu = odczyt_imu(sub_imu.LatestMessage);
    kat_odom = kat_odom + roznica_katow(k_odom, kurs_odom);  kurs_odom = k_odom;
    kat_imu = kat_imu + roznica_katow(k_imu, kurs_imu);      kurs_imu = k_imu;
    droga = hypot(x - x0, y - y0);
    t_odom = czas_odom - czas_odom0;            % czas ze znaczników /odom
    dane(end+1, :) = [t, kat_odom, kat_imu, droga, t_odom]; %#ok<AGROW>

    % warunek końca jazdy
    if isinf(t_stop)
        if obrot
            koniec = abs(kat_imu) >= KAT_CEL * pi / 180;
        else
            koniec = t_odom >= CZAS_JAZDY;
        end
        if koniec || t >= CZAS_MAX
            t_stop = t;
            t_stop_odom = t_odom;
        end
    end

    if isinf(t_stop)
        send(pub_cmd, cmd);
    else
        send(pub_cmd, stop);
        if t - t_stop >= CZAS_DOBIEGU
            break;
        end
    end
    pause(DT);
end
clear sprzatanie                % robot już stoi; onCleanup tylko na wypadek Ctrl+C w pętli

% ---------------- wyniki ----------------
wynik.tryb = string(tryb);
wynik.t = dane(:, 1);
wynik.kat_odom_st = dane(:, 2) * 180 / pi;
wynik.kat_imu_st = dane(:, 3) * 180 / pi;
wynik.droga_m = dane(:, 4);
wynik.koniec_odom_st = wynik.kat_odom_st(end);
wynik.koniec_imu_st = wynik.kat_imu_st(end);
wynik.roznica_st = wynik.koniec_odom_st - wynik.koniec_imu_st;
wynik.droga_koniec_m = wynik.droga_m(end);
wynik.czas_zegar_s = t;                      % czas z zegara komputera
wynik.czas_odom_s = czas_odom - czas_odom0;  % czas ze znaczników /odom (w Gazebo: czas symulacji)
wynik.t_odom = dane(:, 5);
wynik.czas_ruchu_odom_s = t_stop_odom;       % czas obrotu do KAT_CEL albo jazdy, w czasie /odom
wynik.tempo = wynik.czas_odom_s / wynik.czas_zegar_s;  % w Gazebo: współczynnik czasu rzeczywistego

fprintf("\nObrót z odometrii kół: %8.1f st.\n", wynik.koniec_odom_st);
fprintf("Obrót z żyroskopu:     %8.1f st.\n", wynik.koniec_imu_st);
fprintf("Różnica (odom - IMU):  %8.1f st.\n", wynik.roznica_st);
fprintf("Droga z odometrii:     %8.3f m\n", wynik.droga_koniec_m);
fprintf("Czas: zegar %.1f s, /odom %.1f s (stosunek %.2f)\n", wynik.czas_zegar_s, wynik.czas_odom_s, wynik.tempo);
fprintf("Czas ruchu do zatrzymania (czas /odom): %.1f s\n", wynik.czas_ruchu_odom_s);

% wartość rzeczywista: znacznik na podłodze / miarka, albo pozycja modelu w Gazebo
if obrot
    wynik.rzeczywiste = input("Rzeczywisty kąt obrotu [st.] (Enter = pomiń): ");
else
    wynik.rzeczywiste = input("Rzeczywista przejechana droga [m] (Enter = pomiń): ");
end

nazwa = "test_" + string(tryb) + "_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
save(nazwa + ".mat", "wynik");

figure("Name", nazwa);
subplot(2, 1, 1);
plot(wynik.t_odom, wynik.kat_odom_st, wynik.t_odom, wynik.kat_imu_st);
grid on; xlabel("czas z /odom [s]"); ylabel("obrót [st.]");
legend("odometria kół (/odom)", "żyroskop (/imu/data)", "Location", "best");
subplot(2, 1, 2);
plot(wynik.t_odom, wynik.droga_m);
grid on; xlabel("czas z /odom [s]"); ylabel("droga z odometrii [m]");
saveas(gcf, nazwa + ".png");
fprintf("Zapisano %s.mat i %s.png\n", nazwa, nazwa);
end

% ======================================================================

function [x, y, kurs, czas] = odczyt_odom(m)
x = double(m.pose.pose.position.x);
y = double(m.pose.pose.position.y);
kurs = kurs_z_kwaternionu(m.pose.pose.orientation);
czas = double(m.header.stamp.sec) + 1e-9 * double(m.header.stamp.nanosec);
end

function kurs = odczyt_imu(m)
kurs = kurs_z_kwaternionu(m.orientation);
end

function kurs = kurs_z_kwaternionu(q)
% kąt obrotu wokół osi z (yaw) z kwaternionu [w, x, y, z]
w = double(q.w); x = double(q.x); y = double(q.y); z = double(q.z);
kurs = atan2(2 * (w * z + x * y), 1 - 2 * (y^2 + z^2));
end

function d = roznica_katow(a, b)
% różnica kątów a - b sprowadzona do przedziału [-pi, pi]
d = atan2(sin(a - b), cos(a - b));
end
