function parametry = parametry_robota()
% wspolne parametry modeli mapowania i nawigacji (jednostki: m, rad, s)
stopnie_na_radiany = pi / 180;

% 0. krok modelu
parametry.krok = 0.1;                        % krok czasowy symulacji [s] (10 hz)

% 1. robot i lidar
parametry.dlugosc_robota = 0.26;             % dlugosc obrysu robota [m]
parametry.szerokosc_robota = 0.24;           % szerokosc obrysu robota [m]
parametry.montaz_lidaru = [0.04, 0.0, pi / 2]; % pozycja lidaru na robocie [x, y, obrot]
parametry.min_zasieg = 0.14;                 % minimalny uzyteczny zasieg skanu [m]
parametry.max_zasieg = 5.5;                  % maksymalny uzyteczny zasieg skanu [m]
parametry.prog_filtru = 0.10;                % prog wykrywania krawedzi przeszkod [m]

% 2. mapa zajetosci (log odds)
parametry.rozdzielczosc = 0.05;              % bok pojedynczej komorki siatki [m]
parametry.rozmiar_mapy = 400;                % rozmiar mapy w komorkach (400x400 = 20x20 m)
parametry.waga_zajeta = 0.5;                 % przyrost log odds dla przeszkody
parametry.waga_wolna = -0.4;                 % spadek log odds dla wolnej przestrzeni
parametry.min_log_odds = -2.0;               % dolne nasycenie log odds
parametry.max_log_odds = 3.5;                % gorne nasycenie log odds
parametry.prog_zajeta = 0.6;                 % prog uznania komorki za zajeta
parametry.prog_wolna = -0.35;                % prog uznania komorki za wolna
parametry.sigma_pola = 0.05;                 % rozmycie pola wiarygodnosci (lokalnie) [m]
parametry.sigma_globalna = 0.15;             % rozmycie pola przy lokalizacji globalnej [m]

% 3. filtr kalmana (ekf)
parametry.szum_drogi = 0.10;                 % szum predykcji zalezny od przebytej drogi
parametry.szum_obrotu = 0.10;                % szum predykcji zalezny od kata obrotu
parametry.szum_kursu = 0.05;                 % dryf kursu na metr przejechanej drogi [rad/m]
parametry.szum_staly = [0.003, 0.3 * stopnie_na_radiany]; % staly szum procesowy [m, rad]
parametry.szum_pomiaru_xy = 0.015;           % odchylenie standardowe pomiaru pozycji [m]
parametry.szum_pomiaru_kat = 0.7 * stopnie_na_radiany; % odchylenie standardowe pomiaru kursu [rad]
parametry.prog_bramki = 11.34;               % prog bramkowania pomiarow (chi2, 99%)
parametry.max_niepewnosc = 0.35;             % maksymalna dopuszczalna niepewnosc pozycji [m]

% 4. dopasowanie skanu i aktualizacja mapy
parametry.liczba_punktow_dopasowania = 150;  % liczba punktow skanu uzywanych w dopasowaniu
parametry.okno_xy = 0.08;                    % promien przeszukiwania pozycji [m]
parametry.okno_kat = 4 * stopnie_na_radiany; % zakres przeszukiwania kursu [rad]
parametry.min_jakosc = 0.35;                 % minimalna jakosc dopasowania skanu
parametry.min_znanych = 30;                  % minimalna liczba punktow na znanej mapie
parametry.limit_zlych_skanow = 5;            % limit zlych skanow w mapowaniu (0.5 s)
parametry.limit_zgubienia = 15;              % limit zlych skanow w nawigacji (1.5 s)
parametry.prog_wpisu_droga = 0.05;           % przesuniecie wyzwalajace wpis do mapy [m]
parametry.prog_wpisu_kat = 3 * stopnie_na_radiany; % obrot wyzwalajacy wpis do mapy [rad]
parametry.prog_wpisu_czas = 1.0;             % okres wpisu do mapy podczas postoju [s]

% 5. lokalizacja globalna
parametry.krok_globalny = 0.20;              % krok siatki przeszukiwania pozycji [m]
parametry.kat_globalny = 4 * stopnie_na_radiany; % krok katowy przeszukiwania kursu [rad]
parametry.min_jakosc_globalna = 0.40;        % minimalny wynik akceptacji pozycji

% 6. planowanie trasy a*
parametry.min_odstep = 0.25;                 % minimalny dystans srodka robota od przeszkody [m]
parametry.odstep_obrotu = 0.23;              % wymagany odstep do obrotu w miejscu [m]
parametry.odstep_komfortowy = 0.35;          % odleglosc bez dodatkowego kosztu bliskosci [m]
parametry.waga_sciany = 4;                   % waga kary za zblizanie sie do przeszkod
parametry.tolerancja_celu = 0.12;            % promien zaliczenia punktu docelowego [m]

% 7. eksploracja
parametry.okres_planowania = 2.0;            % okres przeliczania celu eksploracji [s]
parametry.min_nieznanych = 3;                % min. liczba nieznanych komorek w otoczeniu granicy
parametry.limit_braku_postepu = 10;          % czas po ktorym nieosiagalny cel jest odrzucany [s]

% 8. sterowanie i bezpieczenstwo
parametry.predkosc_max = 0.18;               % maksymalna predkosc liniowa [m/s]
parametry.obrot_max = 0.6;                   % maksymalna predkosc katowa [rad/s]
parametry.predkosc_min = 0.06;               % minimalna predkosc liniowa [m/s]
parametry.obrot_min = 0.45;                  % minimalna predkosc katowa [rad/s]
parametry.wyprzedzenie = 0.35;               % odleglosc lokalnego punktu sledzenia na trasie [m]
parametry.kat_obrotu = 15 * stopnie_na_radiany; % prog bledu kursu dla obrotu w miejscu [rad]
parametry.waga_przyciagania = 1.0;           % waga sily przyciagajacej do celu
parametry.waga_odpychania = 0.0015;          % waga sily odpychajacej od przeszkod
parametry.zasieg_odpychania = 0.25;          % zasieg dzialania przeszkod od obrysu robota [m]
parametry.wzmocnienie_kursu = 1.5;           % wzmocnienie regulatora p kursu
parametry.dystans_stop = 0.20;               % dystans awaryjnego zatrzymania przed przeszkoda [m]
parametry.dystans_zwalniania = 0.50;         % dystans rozpoczecia redukcji predkosci [m]
parametry.zapas_boczny = 0.02;               % boczny margines bezpieczenstwa pasa ruchu [m]
parametry.limit_braku_skanu = 0.4;           % maksymalny czas bez nowego skanu (watchdog) [s]
end