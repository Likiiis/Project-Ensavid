# Symulacja (SITL)

ArduPlane 4.7.1 uruchomiony na komputerze, z **tym samym kodem co na płytce** (łącznie z łatkami z `firmware/patches/`),
oraz z własnym modelem fizyki tego płatowca w Pythonie (`ensavid/sim/`). SITL i model rozmawiają przez interfejs JSON
ArduPilota (UDP 9002): ArduPilot wysyła PWM wyjść, model odsyła stan samolotu.

Model odwzorowuje to, co jest nietypowe w tym samolocie: brak lotek, ogon obracany w dwóch osiach (wyjścia 5 i 6), dwa silniki
ciągnące, po jednym na stronę (wyjścia 1 i 2, `ThrottleLeft`/`ThrottleRight`) i przechył powstający wyłącznie ze sprzężenia ślizg → przechył
(wznios). Do tego ziemia (start z kół), bateria 3S ze spadkiem napięcia pod obciążeniem i pitot.

## Instalacja (Linux, raz)

**A. Bez kompilacji (zalecane, Linux x86_64):** gotowy, statyczny SITL z łatkami projektu z gałęzi `prebuilt`.
```
python3 -m venv .venv && . .venv/bin/activate
pip install -e '.[dev]'
sim/get_sitl.sh                 # pobiera binarium przez git (repo prywatne), sprawdza SHA-256 z sim/prebuilt-sitl.sha256
```

**B. Kompilacja u siebie** (potrzebne m.in. przy zmianie łatek firmware):
```
pip install 'empy==3.3.4' pexpect future dronecan intelhex
firmware/build.sh sitl          # pobiera ArduPilot 4.7.1 do .cache/, nakłada łatki, buduje SITL (kilka minut)
```
Sprawdzone (build + `pytest -m sitl`): Ubuntu 24.04 (GCC 13, Python 3.13) i Fedora 44 (GCC 16.2, Python 3.14).
Na GCC 16.2+ czysty ArduPilot 4.7.1 staje na
`AC_PID.cpp: ... may be used uninitialized`; naprawia to łatka `firmware/patches/0002-waf-gcc16-warnings.patch` (`docs/firmware.md`).

Gdy coś nie działa: `tools/doctor.sh` sprawdza Pythona, venv, binarium SITL, wolne porty i wymagania kompilacji
(m.in. `empy` 3.3.4: wersja 4.x psuje build ArduPilota) i podaje polecenie naprawy dla każdego braku.

Kolejność wyboru binarium: zmienna `ENSAVID_SITL_BIN`, lokalny build (B), pobrane (A). Po zmianie łatek w `firmware/patches/`
nowe binarium do `prebuilt` buduje się poleceniem `firmware/build.sh sitl-release`; `sim/get_sitl.sh` ostrzega, gdy pobrane
pochodzi ze starszego zestawu łatek.

## Uruchomienie

```
sim/run_sitl.sh pilot     # sterowanie z pilota: RC z modelu (jak odbiornik CRSF), GCS: TCP 127.0.0.1:5760 (= USB do FC)
sim/run_sitl.sh laptop    # sterowanie z laptopa: brak odbiornika RC, SERIAL1 wysyła MAVLink na UDP 14550 jak Backpack Pocket
```

Tailsitter (start z ogona, zawis, lądowanie pionowe): `VTOL=1 sim/run_sitl.sh pilot`. Ładuje `params/tailsitter.param`
i stawia model na ogonie; opis w `docs/vtol.md`.

- Profil pilot: drążki ustawia się, wysyłając JSON na port sterujący modelu, np.
  `echo '{"rc_5": 2000}' | nc -u -w0 127.0.0.1 9003` (CH5 = uzbrojenie), `{"rc_6": 1500}` (FBWA), `{"rc_4": 1800}` (roll w prawo).
- Profil laptop: QGroundControl / Mission Planner łączą się po UDP 14550 dokładnie tak jak z prawdziwym Pocket.
- Powietrze na ten sam port: `{"wind": [0, 6, 0]}` (m/s, N/E/D, kierunek ruchu powietrza: tu na wschód), `{"turbulence": 1.5}`
  (porywy, m/s), `{"temperature_offset": 15}` (°C ponad atmosferę wzorcową). Od startu: `SIM_AIR="--wind 0 6 0 --turbulence 1.5"
  sim/run_sitl.sh pilot`. Szczegóły w sekcji „Powietrze”.
- Zapis stanu modelu do analizy: `SIM_AIR="--trace /tmp/trace.txt"`: co 20 ms czasu symulacji wiersz z czasem, serwami 1–6,
  pozycją, kątami, prędkościami obrotu, prędkością, odczytem pitota i ciągiem silników (nagłówek w pierwszej linii).
- SITL nie reaguje na SIGTERM; zatrzymanie: Ctrl+C w terminalu lub `kill -9`. Skrypt odmawia startu, gdy port 5760 jest zajęty,
  i podaje PID starego SITL.

## Latanie aparaturą (Pocket jako joystick USB)

Pocket podłączony kablem USB działa jak joystick, a `ensavid.sim.joystick` przekazuje jego kanały do symulacji. Lata się wtedy
tymi samymi drążkami, przełącznikami i mikserem modelu co w powietrzu (CH2 pitch, CH3 gaz, CH4 roll, CH5 uzbrojenie, CH6 tryby).

1. Pocket: podłącz USB i wybierz **USB Joystick (HID)**. W ustawieniach modelu (*USB Joystick*) zostaw tryb **Classic**:
   wyjścia kanałów CH1–CH8 są wtedy osiami joysticka 0–7.
2. Sprawdź kanały: `python -m ensavid.sim.joystick --show` i poruszaj drążkami i przełącznikami. Inny układ osi: `--map`
   (numer osi dla CH1..CH8, np. `--map 0,1,2,3,4,5,6,7`), odwrócenie kanału: `--reverse 2`.
3. Lot, w dwóch terminalach:
   ```
   sim/run_sitl.sh pilot
   python -m ensavid.sim.joystick                    # RC do modelu, jak odbiornik CRSF
   ```
   Profil laptop: `sim/run_sitl.sh laptop` i `python -m ensavid.sim.joystick --override sitl`. Mostek wysyła wtedy
   `RC_CHANNELS_OVERRIDE` (system 255, komponent 68) tak jak odbiornik ELRS w trybie MAVLink.
4. Podgląd w QGroundControl: w profilu pilot dodaj łącze TCP 127.0.0.1:5760, w profilu laptop QGC sam znajdzie UDP 14550.
   Start (sprawdzony w testach): CH5 w górę (uzbrojenie), w QGC tryb TAKEOFF (samolot sam rozpędza się i wznosi),
   potem CH6 w środek = FBWA i dalej drążkami; CH6 w górę = RTL.

- Zatrzymanie mostka (Ctrl+C) albo odłączenie kabla działa jak wyłączenie nadajnika. W profilu pilot włącza się failsafe RC,
  w profilu laptop po `RC_OVERRIDE_TIME` ten sam failsafe co przy utracie łącza ELRS. Nadajnik „włącza” z powrotem ponowne
  uruchomienie mostka albo `{"rc_off": false}` wysłane na port 9003.
- Gdy działa mostek, nie wysyłaj ręcznie `rc_*` na port 9003: mostek nadpisze je w ciągu 40 ms.
- Urządzenie `/dev/input/js*`. Na Fedorze zalogowany użytkownik ma do niego dostęp; jeśli nie, dodaj się do grupy `input`.

Parametry: `params/baseline.param` + profil + `sim/sitl.param` (tylko różnice wymagane przez SITL: piny baterii, sterownik pitota).
**`sim/sitl.param` nigdy nie wgrywaj na prawdziwy FC.**

## Model płatowca: `sim/airframe.json`

Model jest **złożony z części**. Każda powierzchnia nośna jest liczona osobno, z powietrzem, które naprawdę do niej dochodzi:

| Część (`surfaces`) | Ile | Co widzi |
|---|---|---|
| skrzydło | 3 pasy na stronę: przy kadłubie, za śmigłem (0,9 × średnica śmigła minus gondola), zewnętrzny | ruch samolotu + obrót (ω × r); pas za śmigłem także strumień śmigła (75 % przyrostu prędkości, śmigło jest tuż przed krawędzią natarcia) |
| statecznik poziomy (część ogona na przegubie) | 2 pasy na stronę: wewnętrzny i zewnętrzny w strumieniu śmigła | jw. + odchylenie strugi za skrzydłem (`downwash`); wychylenie ogona w pitch zmienia jego kąt |
| płetwy (usterzenie H) | 2, na ±178 mm, prawie całe w strumieniu śmigła | jw.; wychylenie ogona w yaw zmienia ich kąt |
| kadłub, gondole, przegub | opór w trzech osiach (`body.drag_area_m2`) | przepływ wzdłuż i w poprzek |

Dla każdej części liczony jest jej własny kąt natarcia z lokalnej prędkości, z niego współczynnik siły nośnej (liniowo do
przeciągnięcia, potem płaska płyta: działa przy każdym kącie, także 90° w zawisie i przy opływie od tyłu) i oporu
(profilowy + indukowany z wydłużenia), a siły i momenty sumują się względem środka ciężkości. Tłumienie we wszystkich osiach,
stateczność, skuteczność ogona i przechył od różnicy ciągu wynikają z tego same, nie są osobnymi liczbami.
Do tego silniki: ciąg, moment reakcyjny przeciwbieżnych śmigieł i prędkość ich strumienia (teoria pędu), która zasila
powierzchnie za nimi. W zawisie tailsittera to strumień na ogonie daje sterowanie.

Ziemia (`ground.type`): `runway` (koła na pasie, klasyczny start; obecne testy) albo `contacts`: samolot stoi pionowo na ogonie,
na końcówkach płetw i końcu stożka (sprężyny z tłumieniem i tarciem). Z CAD: stożek wystaje 10 mm poza płetwy, przez co
samolot przechyla się o ok. 8° i przewraca (w osi pochylania podstawa ma tylko ±70 mm przy środku ciężkości ok. 0,53 m nad
ziemią). Model przyjmuje stożek równo z płetwami. Gdy samolot się przewróci, kładzie się na końcówkach skrzydła, krawędziach
płetw i nosie (dodatkowe punkty styku), zamiast zapadać się w ziemię.

Geometria pochodzi z modelu CAD (`_source`). Nachylenia krzywych nośnych, przeciągnięcie, opory, masa (1,45 kg), bezwładność,
współczynniki strumienia i silniki to **szacunki** (pole `_estimates`). Silniki w modelu to **wymaganie** dla nowych
(1,15 kgf na silnik na 3S ze śmigłem 8"), nie obecne A2212.

## Charakterystyki aerodynamiczne

```
python -m ensavid.sim.aero      # biegunowa z trymem, przeciągnięcie, doskonałość, tabela lotu poziomego, pochodne, kontrola AIRSPEED_*
```
Raport liczy wszystko tym samym modelem sił, którym lata symulacja (suma części, bez strumienia śmigła), z trymem sterem
wysokości. Na obecnych danych:

| Wielkość | Wartość |
|---|---|
| obciążenie powierzchni, wydłużenie | 90 g/dm², 5,0 |
| CLmax z trymem / prędkość przeciągnięcia | 0,83, **13,1 m/s** |
| najlepsza doskonałość | 9,1 przy 14,6 m/s |
| zapas stateczności | 17 % cięciwy (środek ciężkości na 27 % cięciwy, założony) |
| trym przy ogonie w neutrum | 25 m/s: w wolniejszym locie ogon jest stale wychylony w górę (zaklinowanie skrzydła 2,9°, statecznik 0°) |
| ciąg / ciężar (wymagane silniki) | 23 N / 14,2 N = 1,62 |
| lot poziomy | 16 m/s przy 43 % gazu (4 A), 18 m/s przy 50 % (7 A), **maks. ok. 23 m/s** |

Pochodne stateczności wynikające z modelu (przy 16 m/s, na radian): `cl_alpha` 4,75, `cm_alpha` −0,85, `cm_q` −7,9, `cm_de` 1,52,
`cn_beta` 0,18, `cn_dr` 0,18, `cy_beta` −0,87, **`cl_beta` 0** (brak wzniosu), `cl_p` −0,65, `cl_r` 0,12, `cn_r` −0,19.
To zastępuje wcześniejsze ręczne szacunki całego samolotu; porównanie z VSPAERO/AVL pokaże, ile są warte.

Przechył: ślizg nie przechyla samolotu. Przechył dają strumień śmigła na skrzydle (więcej gazu po jednej stronie = więcej siły
nośnej po tej stronie), moment reakcyjny przeciwbieżnych śmigieł i prędkość kątowa odchylania (w skręcie zewnętrzne skrzydło
leci szybciej). Dlatego kierunki obrotu silników są ustalone (`docs/wiring.md`, sekcja 7).

Prędkości w baseline (16 / 18 / 21 m/s, `TRIM_THROTTLE` 50 %) wynikają z tego raportu dla wymaganych silników.
Raport ostrzega, że `AIRSPEED_MAX` jest mniej niż 1,5 × `AIRSPEED_MIN`: zakres prędkości jest wąski (małe skrzydło).
**Masa decyduje o wszystkim**: przeciągnięcie rośnie z pierwiastkiem masy. Po zważeniu wpisz masę do `sim/airframe.json`
i uruchom raport ponownie.

## Powietrze

| | W modelu | W rzeczywistości |
|---|---|---|
| gęstość | atmosfera wzorcowa (ISA) dla wysokości lotniska + wysokości lotu, z przesunięciem temperatury | zależy od ciśnienia, temperatury i (słabo) wilgotności: w Polsce ok. 1,13–1,34 kg/m³ |
| wysokość lotniska | z `SITL_HOME` (domyślnie lotnisko testowe ArduPilota, 584 m n.p.m., gęstość 1,158 kg/m³, czyli 95 % normy) | Twoje lotnisko: ustaw `SITL_HOME=lat,lon,wysokość_n.p.m.,kurs` |
| wiatr | stały wektor | zmienny, słabnie przy ziemi |
| porywy | turbulencja: losowe porywy o zadanej sile (odchylenie standardowe na oś), skorelowane na ok. 100 m (proces Gaussa–Markowa, uproszczony model Drydena) | turbulencja, termika, rotory za przeszkodami |
| pitot | ciśnienie dynamiczne od nosa (plus szum SITL): dokładnie do 20° od osi, dalej coraz mniej, zero przy 90° i dla przepływu od tyłu (to samo prawo co w modelach ArduPilota). W zawisie tailsittera powietrze idzie z boku lub od ogona, więc pitot pokazuje ok. 0 | błąd ustawienia i kalibracji (`ARSPD_RATIO`), szum |

Jak to widzi autopilot: pitot mierzy ciśnienie dynamiczne, czyli **prędkość równoważną (EAS)**, i w EAS są `AIRSPEED_*`.
Przeciągnięcie wypada zawsze przy tej samej EAS, więc `AIRSPEED_MIN` chroni niezależnie od pogody. Rzadsze powietrze
(wysoko, upał) zabiera natomiast ciąg śmigieł. Na tym płatowcu:

| Warunki | gęstość | ciąg / ciężar | maks. lot poziomy (EAS) |
|---|---|---|---|
| zima, 100 m n.p.m., −11 °C | 108 % | 1,75 | 24,2 m/s |
| norma, poziom morza, 15 °C | 100 % | 1,62 | 23,2 m/s |
| lato, 200 m n.p.m., 32 °C | 92 % | 1,49 | 22,2 m/s |

(z wymaganymi silnikami). Stąd `AIRSPEED_MAX` 21 m/s w baseline. Dla tailsittera ważniejszy jest ciąg do ciężaru w zawisie:
w upał spada z 1,62 do 1,49. Przeliczenie dla innych warunków: `python -m ensavid.sim.aero --alt 200 --temp-offset 17`.
Prędkość względem ziemi rośnie w rzadkim powietrzu: przeciągnięcie 13,1 m/s EAS to 13,6 m/s prędkości rzeczywistej w upale.

Wcześniej model liczył zawsze z gęstością na poziomie morza, a SITL przeliczał pitot dla 584 m. Autopilot widział wtedy
prędkość o ok. 3 % mniejszą od tej, którą „czuł” model. Teraz obie strony używają tej samej atmosfery; przy temperaturze innej
niż wzorcowa model tak koryguje prędkość wysyłaną do SITL, żeby odczyt pitota odpowiadał prawdziwemu ciśnieniu dynamicznemu.

W wietrze i porywach (misja AUTO, test `pytest -m sitl -k wind`; tabela zmierzona jeszcze na poprzedniej wersji modelu:
współczynniki całego samolotu, silniki A2212, prędkości 15/16/18 m/s; do powtórzenia w konfiguracji VTOL):

| Powietrze | czas misji | błąd przechyłu RMS | min. prędkość (EAS) |
|---|---|---|---|
| bez wiatru | 60 s | 6,2° | 14,0 m/s |
| wiatr 6 m/s + porywy 1,5 m/s | 81 s | 10,0° | 12,0 m/s |
| wiatr 8 m/s + porywy 2,5 m/s | 149 s | 4,8° | 12,1 m/s |

Misja się udaje, ale w porywach prędkość schodzi do przeciągnięcia (12,2 m/s): wąski zakres prędkości tego płatowca
(15–18 m/s) zostawia na porywy mało zapasu. Na pierwsze loty: słaby wiatr, bez porywów.

## Testy

```
pytest              # szybkie testy jednostkowe (parametry, preflight, fizyka), < 1 s
pytest -m sitl      # pełne loty w SITL, ok. 10 min
tools/check.sh --sitl   # wszystko naraz (nie ma CI na GitHubie, uruchamiaj przed pushem)
```

`pytest -m sitl` sprawdza:
1. **Profil pilot:** preflight bez błędów, uzbrojenie przełącznikiem CH5, start w TAKEOFF, FBWA z CH6, drążek roll (CH4) daje przechył w prawo,
   RTL z CH6.
2. **Profil laptop:** strumienie `MAV2_*` po UDP 14550, uzbrojenie przez `RC_CHANNELS_OVERRIDE`, start, po utracie łącza ELRS → RTL.
3. **Łatka `ROLL_DT_GAIN`:** przy `RUDD_DT_GAIN=0` drążek roll sam rozdziela gaz lewy/prawy.
4. **Sterowanie z laptopa:** wgranie misji po łączu jak przez ELRS, lot AUTO przez punkty, potem „leć tutaj” w GUIDED.
5. **Wiatr i porywy:** misja AUTO przy wietrze bocznym 6 m/s i porywach 1,5 m/s: wszystkie punkty, bez utraty wysokości (powyżej 35 m).
6. **Mostek joysticka (Pocket po USB):** sztuczny joystick (FIFO) → mostek → SITL w obu profilach: drążek CH4 dochodzi do FC,
   uzbrojenie CH5, FBWA z CH6; zamknięcie mostka w profilu pilot daje failsafe RC.

## Co symulacja już wykazała

- Przechył przez ogon i różnicę ciągu działa w modelu: FBWA trzyma zadany przechył do `ROLL_LIMIT_DEG` (30°), RTL wraca nad start.
- **Strojenie przechyłu na płatowcu z CAD** (misja AUTO, błąd przechyłu RMS względem zadanego; zmierzone na poprzedniej wersji
  modelu, przed modelem z części i wymaganymi silnikami):

  | Ustawienia | błąd RMS | uwagi |
  |---|---|---|
  | domyślne ArduPlane | 17° | przelot 12 m/s: samolot leci na granicy przeciągnięcia (min. 9,7 m/s), gaz ~90 % |
  | prędkości 15/16/19 m/s, domyślne wzmocnienia | 30° | przechył narasta powoli (12–14°/s) i przestrzeliwuje do 38–44° |
  | + `ROLL_DT_GAIN=40` (własny firmware) | 17° | |
  | wzmocnienia z AUTOTUNE w SITL (FF 1,5, P 2,05, I 1,5) | 5,3° (6,1° bez `ROLL_DT_GAIN`) | P i I daleko poza zakresem z dokumentacji |
  | **baseline: FF 1,0, P 0,35, I 0,6, D 0,03** | **6,5°** | skok do 30° w ok. 2 s bez przestrzału |

  Domyślne wzmocnienia są dobrane pod lotki; tutaj przechył robią ster kierunku i różnica ciągu, które działają dużo słabiej
  i z opóźnieniem. Własny firmware (`ROLL_DT_GAIN`) poprawia wynik tylko trochę, więc do pierwszych lotów wystarcza oficjalny 4.7.1.
- W profilu laptop **utrata samego laptopa nie wywołuje failsafe'u**. Utrata łącza ELRS: 9 s na ostatnich drążkach, ok. 1 s MANUAL na zerowym gazie, potem RTL.
  Szczegóły i odrzucona próba poprawki: `docs/control-modes.md`.
- **Failsafe baterii, wprowadzone do baseline: `BATT_FS_VOLTSRC=1`.** Przy pakiecie naładowanym w połowie (11,45 V spoczynkowo)
  wznoszenie na pełnym gazie (ok. 45 A, napięcie spada do ok. 10 V) z surowym napięciem (`=0`) dawało **fałszywy** alarm i RTL.
  Co gorsze, gdy pilot wyszedł z tego RTL, później **naprawdę** pusty pakiet nie wywołał już żadnego alarmu. Z kompensacją spadku (`=1`)
  fałszywego alarmu nie ma, a prawdziwe rozładowanie daje failsafe po `BATT_LOW_TIMER` (10 s) → RTL. Test: `pytest -m sitl -k battery`.
  Warunek: kompensacja liczy opór pakietu z pomiaru prądu, więc `BATT_AMP_PERVLT` musi być skalibrowany (`docs/bring-up.md`).
  Pomiar powyżej był na wcześniejszym układzie z 4 silnikami (45 A). Z silnikami wymaganymi dla tailsittera pełny gaz to ok. 53 A
  i pół pakietu spada pod obciążeniem do ok. 9,8 V, czyli poniżej `BATT_LOW_VOLT` (10,5 V): bez kompensacji alarm byłby pewny.
  ArduPilot uczy się oporu pakietu ze zmian prądu, licząc od chwili, gdy prąd jest większy od zera. Model ma dlatego stały pobór
  elektroniki 0,4 A (FC, odbiornik, GPS, serwa): bez niego estymator startował dopiero przy 53 A, nie widział napięcia
  spoczynkowego i kompensacja nie działała (fałszywy alarm w SITL, którego na prawdziwym sprzęcie by nie było).

## Ograniczenia modelu

Prosta aerodynamika (współczynniki liniowe + przeciągnięcie). Strumień śmigła i moment reakcyjny liczone uproszczoną teorią pędu
(bez zawirowania strumienia i bez jego wpływu na ogon), bez efektu przypowierzchniowego, płaski pas startowy (model startuje
z kół, choć płatowiec ich nie ma). Powietrze: atmosfera wzorcowa z przesunięciem temperatury, stały wiatr bez gradientu przy ziemi,
porywy tylko liniowe (bez wirowych porywów przechylających skrzydło), bez termiki i wilgotności. Ciąg śmigieł skaluje się
wprost z gęstością (w rzeczywistości silnik w rzadszym powietrzu kręci się trochę szybciej, więc traci nieco mniej). Wyniki są jakościowe: służą do sprawdzenia konfiguracji, trybów i failsafe'ów
oraz do wychwycenia błędów, nie zastępują testów na ziemi ani ostrożnego pierwszego lotu.
