function wynik = ocena_eksploracji(sila_wirowa)
% Ocena eksploracji modelu robot_zwiadowca.slx (uruchamiać po zatrzymaniu symulacji).
% Zapisane wejścia bloku mozg_potencjalny (skan i pozycja z czasem z /odom) są
% podawane krok po kroku do kopii części 2-4 tego bloku (mapa, lista zakazana,
% wybór celu). Daje to tę samą mapę i listę zakazaną co w symulacji oraz krok,
% w którym blok nie znalazł już celu, czyli koniec eksploracji.
% Części 5-7 (siły i prędkości) nie zmieniają mapy, więc nie są powtarzane.
% sila_wirowa - wzmocnienie siły wirowej ustawione w bloku (1, 0,5, 0,3 albo 0),
%               tylko do opisu wyniku i nazwy pliku

out = evalin('base', 'out');
skan = jako_wiersze(out.skan, 360);       % zakresy z Read Scan, N x 360
p = jako_wiersze(out.pozycja, 4);          % [x y kurs czas_odom], N x 4
N = size(p, 1);

% --- część 1 bloku: pamięć ---
map_grid = -1 * ones(200, 200);
aktualny_cel = [p(1,1), p(1,2)];
ma_cel = 0;
ostatnia_pozycja = [p(1,1), p(1,2)];
licznik_utkniecia = 0;
punkty_tabu = zeros(0, 2);

k_koniec = 0;
liczba_celow = 0;
cele = zeros(0, 3);                        % [czas_odom x y] każdego wybranego celu
for k = 1:N
    ranges = skan(k,:)';
    pose = p(k,1:3);
    rob_x_idx = round(pose(1) * 10) + 100;
    rob_y_idx = round(pose(2) * 10) + 100;

    % --- część 2: aktualizacja mapy (kopia z bloku) ---
    r_wolne = 15;
    for y = max(1, rob_y_idx - r_wolne) : min(200, rob_y_idx + r_wolne)
        for x = max(1, rob_x_idx - r_wolne) : min(200, rob_x_idx + r_wolne)
            if sqrt((x - rob_x_idx)^2 + (y - rob_y_idx)^2) <= r_wolne
                if map_grid(y, x) == -1
                    widoczny = true;
                    num_steps = max(abs(x - rob_x_idx), abs(y - rob_y_idx));
                    if num_steps > 0
                        step_x = (x - rob_x_idx) / num_steps;
                        step_y = (y - rob_y_idx) / num_steps;
                        for s = 1:num_steps
                            cx = round(rob_x_idx + s * step_x);
                            cy = round(rob_y_idx + s * step_y);
                            if cx >= 1 && cx <= 200 && cy >= 1 && cy <= 200
                                if map_grid(cy, cx) == 1
                                    widoczny = false;
                                    break;
                                end
                            end
                        end
                    end
                    if widoczny
                        map_grid(y, x) = 0;
                    end
                end
            end
        end
    end

    valid = ranges > 0.15 & ranges < 5.0;
    angles = linspace(0, 2*pi, length(ranges))' + pose(3);
    obs_x = pose(1) + ranges(valid) .* cos(angles(valid));
    obs_y = pose(2) + ranges(valid) .* sin(angles(valid));
    idx_x = round(obs_x * 10) + 100;
    idx_y = round(obs_y * 10) + 100;
    in_bounds = idx_x >= 1 & idx_x <= 200 & idx_y >= 1 & idx_y <= 200;
    idx_x = idx_x(in_bounds);
    idx_y = idx_y(in_bounds);
    for i = 1:length(idx_x)
        map_grid(idx_y(i), idx_x(i)) = 1;
    end

    % --- część 3: lista zakazana (kopia z bloku) ---
    if ma_cel == 1
        licznik_utkniecia = licznik_utkniecia + 1;
        if licznik_utkniecia > 80
            dystans_od_ostatniej = sqrt((pose(1) - ostatnia_pozycja(1))^2 + (pose(2) - ostatnia_pozycja(2))^2);
            if dystans_od_ostatniej < 0.20
                punkty_tabu = [punkty_tabu; aktualny_cel]; %#ok<AGROW>
                ma_cel = 0;
            end
            licznik_utkniecia = 0;
            ostatnia_pozycja = [pose(1), pose(2)];
        end
    else
        licznik_utkniecia = 0;
        ostatnia_pozycja = [pose(1), pose(2)];
    end

    % --- część 4: wybór celu (kopia z bloku) ---
    dystans_do_celu = sqrt((aktualny_cel(1) - pose(1))^2 + (aktualny_cel(2) - pose(2))^2);
    cel_idx_x = round(aktualny_cel(1) * 10) + 100;
    cel_idx_y = round(aktualny_cel(2) * 10) + 100;
    potrzeba_celu = false;
    if ma_cel == 0 || dystans_do_celu < 0.4
        potrzeba_celu = true;
    elseif cel_idx_x >= 1 && cel_idx_x <= 200 && cel_idx_y >= 1 && cel_idx_y <= 200
        if map_grid(cel_idx_y, cel_idx_x) == 1, potrzeba_celu = true; end
    end

    if potrzeba_celu
        najlepszy_dystans_widoczny = inf;
        najlepszy_dystans_ogolny = inf;
        znaleziono_widoczny = false;
        znaleziono_ogolny = false;
        cel_widoczny = [0, 0];
        cel_ogolny = [0, 0];
        for y = 5:2:195
            for x = 5:2:195
                if map_grid(y, x) == 0
                    if map_grid(y+1, x) == -1 || map_grid(y-1, x) == -1 || map_grid(y, x+1) == -1 || map_grid(y, x-1) == -1
                        px = (x - 100)/10;
                        py = (y - 100)/10;
                        jest_tabu = false;
                        for t = 1:size(punkty_tabu, 1)
                            if sqrt((px - punkty_tabu(t, 1))^2 + (py - punkty_tabu(t, 2))^2) < 1.5
                                jest_tabu = true;
                                break;
                            end
                        end
                        if jest_tabu, continue; end
                        dx = x - rob_x_idx; dy = y - rob_y_idx;
                        dist = sqrt(dx^2 + dy^2);
                        if dist > 6
                            blisko_sciany = false;
                            for wy = max(1, y-2):min(200, y+2)
                                for wx = max(1, x-2):min(200, x+2)
                                    if map_grid(wy, wx) == 1
                                        blisko_sciany = true;
                                    end
                                end
                            end
                            if ~blisko_sciany
                                if dist < najlepszy_dystans_ogolny
                                    najlepszy_dystans_ogolny = dist;
                                    cel_ogolny = [px, py];
                                    znaleziono_ogolny = true;
                                end
                                if dist < najlepszy_dystans_widoczny
                                    widoczny = true;
                                    num_steps = max(abs(x - rob_x_idx), abs(y - rob_y_idx));
                                    if num_steps > 0
                                        step_x = (x - rob_x_idx) / num_steps; step_y = (y - rob_y_idx) / num_steps;
                                        for s = 1:num_steps
                                            cx = round(rob_x_idx + s * step_x); cy = round(rob_y_idx + s * step_y);
                                            if cx >= 2 && cx <= 199 && cy >= 2 && cy <= 199
                                                if map_grid(cy, cx) == 1 || map_grid(cy-1, cx) == 1 || map_grid(cy+1, cx) == 1 || map_grid(cy, cx-1) == 1 || map_grid(cy, cx+1) == 1
                                                    widoczny = false; break;
                                                end
                                            end
                                        end
                                    end
                                    if widoczny
                                        najlepszy_dystans_widoczny = dist;
                                        cel_widoczny = [px, py];
                                        znaleziono_widoczny = true;
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end

        if znaleziono_widoczny
            aktualny_cel = cel_widoczny; ma_cel = 1;
            licznik_utkniecia = 0; ostatnia_pozycja = [pose(1), pose(2)];
            liczba_celow = liczba_celow + 1;
            cele(end+1, :) = [p(k,4), aktualny_cel]; %#ok<AGROW>
        elseif znaleziono_ogolny
            aktualny_cel = cel_ogolny; ma_cel = 1;
            licznik_utkniecia = 0; ostatnia_pozycja = [pose(1), pose(2)];
            liczba_celow = liczba_celow + 1;
            cele(end+1, :) = [p(k,4), aktualny_cel]; %#ok<AGROW>
        else
            k_koniec = k;      % blok zatrzymuje robota: brak kandydatów
            break;
        end
    end
end

zakonczona = k_koniec > 0;
if ~zakonczona, k_koniec = N; end
k0 = find(p(:,4) > 0, 1);                  % pierwsza wiadomość z /odom
droga = sum(vecnorm(diff(p(k0:k_koniec, 1:2)), 2, 2));
odczyty = skan(k0:k_koniec, :);
odczyty = odczyty(odczyty > 0 & isfinite(odczyty));

wynik.sila_wirowa = sila_wirowa;
wynik.zakonczona = zakonczona;
wynik.czas_s = p(k_koniec, 4) - p(k0, 4);              % czas symulacji z /odom
wynik.powierzchnia_wolna_m2 = 0.01 * sum(map_grid(:) == 0);
wynik.powierzchnia_zajeta_m2 = 0.01 * sum(map_grid(:) == 1);
wynik.liczba_celow = liczba_celow;
wynik.liczba_tabu = size(punkty_tabu, 1);
wynik.droga_m = droga;
wynik.min_odczyt_m = min(odczyty);
wynik.mapa = int8(map_grid);
wynik.trajektoria = p(k0:k_koniec, :);
wynik.punkty_tabu = punkty_tabu;
wynik.cele = cele;

fprintf("Siła wirowa: %g, eksploracja zakończona: %d\n", sila_wirowa, zakonczona);
fprintf("Czas (czas /odom): %.0f s, droga z /odom: %.1f m\n", wynik.czas_s, droga);
fprintf("Powierzchnia wolna: %.1f m2, zajęta: %.1f m2\n", wynik.powierzchnia_wolna_m2, wynik.powierzchnia_zajeta_m2);
fprintf("Wybrane cele: %d, na liście zakazanej: %d\n", liczba_celow, wynik.liczba_tabu);
fprintf("Najmniejszy odczyt dalmierza: %.2f m\n", wynik.min_odczyt_m);

figure;
osie = ((1:200) - 100) / 10;
imagesc(osie, osie, map_grid, [-1 1]);
set(gca, 'YDir', 'normal'); axis equal tight;
colormap([0.7 0.7 0.7; 1 1 1; 0 0 0]);
hold on;
h1 = plot(wynik.trajektoria(:,1), wynik.trajektoria(:,2), 'b-', 'LineWidth', 1);
h2 = plot(p(k0,1), p(k0,2), 'go', 'MarkerSize', 8, 'LineWidth', 2);
uchwyty = [h1 h2]; opisy = {'trajektoria z /odom', 'start'};
if ~isempty(punkty_tabu)
    uchwyty(end+1) = plot(punkty_tabu(:,1), punkty_tabu(:,2), 'mx', 'MarkerSize', 10, 'LineWidth', 2);
    opisy{end+1} = 'cele z listy zakazanej';
end
legend(uchwyty, opisy, 'Location', 'bestoutside');
xlabel('x [m]'); ylabel('y [m]');
title(sprintf("Eksploracja, siła wirowa %g, czas %.0f s", sila_wirowa, wynik.czas_s));
hold off;

nazwa = "test_eksploracja_wir" + strrep(sprintf("%g", sila_wirowa), ".", "_") + "_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
save(nazwa + ".mat", "wynik");
exportgraphics(gcf, nazwa + ".png");
end

function a = jako_wiersze(a, n)
% dane z To Workspace (dowolny format zapisu) jako macierz N x n
if isstruct(a), a = a.signals.values; end
if isa(a, 'timeseries'), a = a.Data; end
a = double(squeeze(a));
if size(a, 2) ~= n
    a = reshape(a, n, [])';
end
end
