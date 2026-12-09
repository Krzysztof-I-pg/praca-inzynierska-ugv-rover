%% Generowanie ostatecznego wykresu z Mapą i Heatmapą (Wersja z Odbazowaniem)
disp('Łączenie mapy, planu A* i rzeczywistej odometrii...');

% 1. Pobieramy dane z przestrzeni roboczej
pathPlaned_zbazowane = evalin('base', 'pathForRobot');
punkt_startowy = evalin('base', 'punkt_startowy'); % <--- Nasz zapisany start
map = evalin('base', 'map'); 

surowe_dane = evalin('base', 'aktualna_pozycja.signals.values');
dane_2D = squeeze(surowe_dane)'; 
pathTraveled_zbazowane = dane_2D(:, 1:2); 

% ================= 2. ODBAZOWANIE (Powrót do wsp. globalnych) =================
% Dodajemy współrzędne prawdziwego startu, by przesunąć trasę na miejsce
pathPlaned = pathPlaned_zbazowane + punkt_startowy;

X_real = pathTraveled_zbazowane(:, 1) + punkt_startowy(1);
Y_real = pathTraveled_zbazowane(:, 2) + punkt_startowy(2);
% ==============================================================================

% 3. Obliczanie poprawnego uchybu (zagęszczanie ścieżki)
gesta_sciezka = [];
for i = 1:(size(pathPlaned, 1) - 1)
    p1 = pathPlaned(i, :);
    p2 = pathPlaned(i+1, :);
    num_pts = max(2, ceil(norm(p2 - p1) / 0.01)); 
    gesta_sciezka = [gesta_sciezka; linspace(p1(1), p2(1), num_pts)', linspace(p1(2), p2(2), num_pts)'];
end

bledy_sledzenia = zeros(length(X_real), 1);
for i = 1:length(X_real)
    dystanse = sqrt((gesta_sciezka(:,1) - X_real(i)).^2 + (gesta_sciezka(:,2) - Y_real(i)).^2);
    bledy_sledzenia(i) = min(dystanse);
end

% 4. Tworzenie wykresu
figure(4);
show(map); % Tło mapy
hold on;

% Rysowanie Zaplanowanej Ścieżki
p1 = plot(pathPlaned(:,1), pathPlaned(:,2), 'k-', 'LineWidth', 1.5, 'DisplayName', 'Ścieżka zadana'); 

% Rysowanie Trajektorii (Heatmapa)
p4 = scatter(X_real, Y_real, 20, bledy_sledzenia, 'filled', 'MarkerEdgeColor', 'none'); 

% 5. Konfiguracja kolorów i estetyka
colormap('jet');
cb = colorbar;
cb.Label.String = 'Błąd śledzenia (uchyb) [m]';
caxis([0, max(0.2, max(bledy_sledzenia))]); % Skala błędu (zabezpieczenie na min. 0.2m)

title('Analiza trajektorii na tle mapy środowiska');
xlabel('X [m]'); ylabel('Y [m]');
legend([p1, p4], {'Ścieżka zadana (A* + LoS)', 'Rzeczywista trajektoria (uchyb)'}, 'Location', 'northeast');
hold off;