function wynik = test_skan(liczba_skanow)
% TEST_SKAN  Błędne odczyty dalmierza (rozdz. 9.3): zbiera kolejne skany, liczy punkty
% usuwane filtrem z bloku "Przetwarzanie skanu" (rozdz. 6.2) i rysuje skan,
% w którym filtr usunął najwięcej punktów.
%   test_skan()      100 skanów (ok. 10 s)
%   test_skan(300)   dowolna liczba skanów
% W trakcie zbierania można powoli przesuwać lub obracać robota przed krawędzią
% przedmiotu, za którą jest ściana. Wymaga parametry_robota.m na ścieżce MATLAB-a.

if nargin < 1, liczba_skanow = 100; end

p = parametry_robota();
wezel = ros2node("/test_skan");
sub = ros2subscriber(wezel, "/scan", "sensor_msgs/LaserScan", "Reliability", "besteffort", "Depth", 1);
while isempty(sub.LatestMessage)
    pause(0.1);
end

usuniete_w_skanie = zeros(liczba_skanow, 1);
najwiecej = -1;
for k = 1:liczba_skanow
    m = sub.LatestMessage;
    [x, y, usuniety, poprawne] = filtruj(m, p);
    usuniete_w_skanie(k) = sum(usuniety);
    if usuniete_w_skanie(k) > najwiecej
        najwiecej = usuniete_w_skanie(k);
        wynik.x = x; wynik.y = y; wynik.usuniety = usuniety; wynik.poprawne = poprawne;
    end
    pause(0.1);                     % dalmierz podaje ok. 10 skanów na sekundę
end
wynik.usuniete_w_skanie = usuniete_w_skanie;

fprintf("Skanów: %d, odczytów w skanie: %d\n", liczba_skanow, numel(wynik.x));
fprintf("Usuniętych filtrem: razem %d, średnio %.2f na skan, najwięcej %d w jednym skanie\n", ...
    sum(usuniete_w_skanie), mean(usuniete_w_skanie), najwiecej);
fprintf("Skanów, w których filtr coś usunął: %d z %d\n", sum(usuniete_w_skanie > 0), liczba_skanow);

nazwa = "test_skan_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
save(nazwa + ".mat", "wynik");
figure("Name", nazwa);
plot(wynik.x(~wynik.usuniety), wynik.y(~wynik.usuniety), "k.");
hold on;
if any(wynik.usuniety)
    plot(wynik.x(wynik.usuniety), wynik.y(wynik.usuniety), "ro");
end
rectangle("Position", [-p.dlugosc_robota / 2, -p.szerokosc_robota / 2, p.dlugosc_robota, p.szerokosc_robota]);
hold off;
axis equal; grid on; xlabel("x [m] (przód robota)"); ylabel("y [m]");
if any(wynik.usuniety)
    legend("punkty pozostawione", "punkty usunięte filtrem", "Location", "best");
else
    legend("punkty skanu (filtr nic nie usunął)", "Location", "best");
end
saveas(gcf, nazwa + ".png");
end

function [x, y, usuniety, poprawne] = filtruj(m, p)
% to samo co w bloku "Przetwarzanie skanu": zakres, punkty mieszane, szpilki, montaż lidaru
r = double(m.ranges(:));
n = numel(r);
r(~isfinite(r) | r < p.min_zasieg | r > p.max_zasieg) = NaN;
poprawne = sum(isfinite(r));
rp = [r(n); r(1:n - 1)];
rn = [r(2:n); r(1)];
dp = r - rp;
dn = rn - r;
prog = max(p.prog_filtru, 0.05 * r);
usuniety = (abs(dp) > prog & abs(dn) > prog & sign(dp) == sign(dn)) | (dp > prog & -dn > prog);
a = double(m.angle_min) + (0:n - 1)' * double(m.angle_increment) + p.montaz_lidaru(3);
x = p.montaz_lidaru(1) + r .* cos(a);
y = p.montaz_lidaru(2) + r .* sin(a);
end
