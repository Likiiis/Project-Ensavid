# Tailsitter (VTOL)

Samolot startuje z pozycji pionowej, stojąc na ogonie: na czterech końcówkach płetw i końcu stożka. Ląduje pionowo.
W zawisie nośność dają tylko dwa silniki. Ogon na gimbalu steruje w ich strumieniu.

## Jak to działa w ArduPilocie

ArduPlane z QuadPlane w trybie tailsitter (`Q_TAILSIT_ENABLE`, `Q_FRAME_CLASS` 10). W zawisie autopilot liczy kąty
w „widoku VTOL”: samolot stojący pionowo ma tam przechył i pochylenie 0.

| Oś w zawisie | Ruch samolotu | Czym jest sterowana |
|---|---|---|
| pochylenie VTOL | nos (oś ciągu) przechyla się w stronę brzucha lub grzbietu | ster wysokości: statecznik w strumieniu |
| przechył VTOL | oś ciągu przechyla się w stronę skrzydła | ster kierunku (płetwy w strumieniu) i różnica ciągu silników |
| kurs | obrót wokół osi ciągu | różnica ciągu: moment reakcyjny śmigieł i opływ skrzydła za nimi, **tylko z łatką `0003`** |

Drążki: zwykły układ AETR, bez miksera w nadajniku: **CH1 przechył, CH2 pochylenie, CH3 gaz, CH4 kurs**
(`RUDDER_ONLY` 0). W zawisie drążek przechyłu przechyla oś ciągu w bok, czyli samolot przesuwa się w bok. Drążek
kursu obraca samolot wokół osi ciągu. W locie poziomym przechył dalej idzie przez ster kierunku (`KFF_RDDRMIX` 1
z `baseline.param`). Przy `RUDDER_ONLY` 1 ArduPilot czyta przechył i kurs z jednego kanału, więc w zawisie drążek
przechyłu kręcił też kursem i model się przewracał. Pozostałe dokumenty opisują jeszcze stary układ (przechył na CH4).

Tryby z przełącznika CH6: dół **QHOVER** (zawis, gaz = prędkość pionowa), środek **FBWA** (przejście do lotu
poziomego), góra **RTL** (lot do domu jak samolot, potem pionowe lądowanie, `Q_RTL_MODE` 1). Uzbroić można tylko
w trybie VTOL (`Q_OPTIONS` bit 18). Utrata RC w trybie VTOL daje QRTL (bit 5), w locie poziomym RTL jak dotąd.

Przejście do lotu poziomego (QHOVER → FBWA): nos idzie w dół, samolot rozpędza się do ok. 20 m/s i po ok. 6 s jest
w locie poziomym. Powrót (FBWA → QHOVER): regulator samolotu podnosi nos z prędkością 30°/s do 80° i dopiero wtedy
oddaje sterowanie regulatorowi VTOL. Samolot zamienia przy tym prędkość na wysokość, **wznosi się ok. 20 m**,
po kilku sekundach stoi w zawisie.

## Ustawienia

`params/tailsitter.param` ładuje się **po** `baseline.param`, a przed profilem. Nadpisuje `FLTMODE1`/`FLTMODE2`
(QHOVER zamiast MANUAL), `RUDDER_ONLY` i `SERVO3_FUNCTION`/`SERVO4_FUNCTION`; `tools/check_params.py` to wypisuje. Wyjść 3–4 nie da się na tailsitterze wyłączyć: ArduPilot przy każdym starcie daje im funkcje serw przechylania silników (75/76). Nic do nich nie jest podłączone, więc to nieszkodliwe. Wymaga firmware z łatkami (`docs/firmware.md`):
bez `0003` kurs w zawisie nie jest sterowany.

| Parametr | Wartość | Po co |
|---|---|---|
| `RUDDER_ONLY` | 0 | przechył i kurs na osobnych kanałach (CH1, CH4); nadpisuje `baseline.param` |
| `Q_TAILSIT_GSCMSK` / `DSKLD` | 4 / 22,4 | wzmocnienia skalowane z prędkości strumienia (teoria dysku; obciążenie dysku 1,45 kg na dwa śmigła 8") |
| `Q_TAILSIT_MIN_VO` | 12 | minimalny gaz, żeby ogon miał zawsze ≥ 12 m/s strumienia, np. przy szybkim schodzeniu |
| `Q_TAILSIT_ANG_VT` / `RAT_VT` | 80 / 30 | powrót do zawisu: oddanie sterowania dopiero przy 80°; przy domyślnych 45° nos opadał z powrotem |
| `Q_TAILSIT_DTYAW` / `DTYRUD` | ±1 (płatowiec) / 0,87 | kurs przez różnicę ciągu, ster znosi jej uboczny przechył (łatka `0003`; znak: lewe śmigło przeciwnie do wskazówek zegara patrząc od tyłu)  Znak jest w pliku płatowca: `pianka` +1, `aero` −1 (oba silniki odwrócone, `SERVO_BLH_RVMASK` 3) |
| `Q_TAILSIT_VT_R_P` + `Q_A_RAT_RLL_P`/`D` | 2 + 0,3 / 0,006 | przechył VTOL: ster dostaje 2× wyjście regulatora, różnica ciągu 1× |
| `Q_TAILSIT_VT_P_P` + `Q_A_RAT_PIT_P`/`D` | 2 + 0,4 / 0,01 | ster wysokości dostaje 2× wyjście regulatora; potrzebne ok. 0,8, a udokumentowany zakres P kończy się na 0,5 |
| `Q_A_RAT_PIT_FF` | 0 | z domyślnym 0,2 pętla pochylenia w QLAND wpadała w cykl graniczny ±25° przy 1 Hz |
| `Q_A_RAT_YAW_P` / `I` | 1,0 / 0,2 | kurs ma mało momentu (ok. 0,16 N·m przy połowie zakresu różnicy ciągu), domyślne 0,18 to za mało |

Gaz w zawisie to ok. 60 %, prąd ok. 27 A. **Pakiet 2200 mAh starcza na ok. 4 minuty samego zawisu** (do 80 %
pojemności). W locie poziomym przy 18 m/s prąd to ok. 7 A. Zawis tylko na start, przejścia i lądowanie.

## Wyniki w SITL

Model z CAD (`sim/airframe.json`, 1,45 kg), łatki 0001–0003, ustawienia jak wyżej.

| Faza | Wynik |
|---|---|
| start z ogona w QHOVER | odrywa się, ale chwilę po oderwaniu pochyla się o kilkanaście stopni (patrz niżej: zaklinowanie skrzydła) |
| skoki drążkami w QHOVER (40 % wychylenia) | przechył: 12° po 0,6 s, przestrzał do ok. 20°, po puszczeniu wraca do poziomu; kurs ok. 42°/s; pochylenie 14–17° i powrót |
| zawis QLOITER (trzymanie pozycji) | błąd pochylenia RMS ok. 1°, przechyłu 0,2–0,4°, kursu 0,1° |
| przejście do FBWA | 6 s, przechył w ±1°, 20 m/s |
| lot FBWA | stabilny, 21–22 m/s przy gazie 81 % |
| powrót do zawisu | wznosi się z 40 do 63 m, potem stabilny zawis, kurs w ±5° |
| QLAND | zejście 1,5 m/s, potem 0,5 m/s, pochylenie stałe −5,3°, prędkość pozioma 0 |
| przyziemienie | **przewraca się** (pochylenie −7° w chwili dotyku). Ze skrzydłem bez zaklinowania ląduje i stoi (maks. 2,4°) |

Bez łatki `0003` kurs w zawisie obracał się o ok. 15°/s, a przejście do lotu poziomego zaczynało się z tą prędkością
przechyłu (raz skończyło się upadkiem). Z łatką kurs trzyma się przez cały lot.

## Co ogranicza gaz silników

Przegląd z 2026-12 (repo + domyślne wartości ArduPlane 4.7.1). Nasze pliki parametrów i łatki **nie ograniczają** mocy
silników: `THR_MAX`, `Q_M_*`, `BATT_WATT_MAX` mają wartości domyślne. Łatki `0005`/`0006` dotyczą tylko serw ogona.

| Co | Gdzie działa | Wartość | Skutek |
|---|---|---|---|
| `Q_M_SPIN_MAX` | tryby VTOL (QHOVER, QLOITER, QLAND, QRTL) | 0,95 (domyślne) | najwyższe wyjście na silnik to 95 % zakresu DShot |
| drążek gazu w QHOVER | QHOVER | `Q_PILOT_SPD_UP` 2,5 m/s | drążek zadaje prędkość wznoszenia, a nie moc; regulator wysokości sam dobiera gaz (na ziemi narasta stopniowo) |
| `Q_M_SPOOL_TIME` | uzbrojenie w trybach VTOL | 0,5 s | rozkręcenie od biegu jałowego trwa ok. 0,5 s |
| mikser tailsittera (`AP_MotorsTailsitter`) | tryby VTOL | `Q_A_THR_MIX_MAX` 0,5 | przy pełnym gazie różnica ciągu na przechył/kurs (łatka `0003`) obniża mocniejszy silnik: średni ciąg spada, żeby zostało sterowanie |
| `THR_MAX` | FBWA, RTL itd. (MANUAL też) | 100 % | pełny drążek = 100 % |
| `AIRSPEED_MAX` | tryby z automatycznym gazem w locie poziomym | 21 m/s | autopilot zdejmuje gaz powyżej |
| `Q_M_BAT_CURR_MAX`, `Q_M_BAT_VOLT_MAX/MIN`, `BATT_WATT_MAX` | wszędzie | 0 (wyłączone) | brak ograniczenia prądem / mocą |
| `motortest` | na stole, rozbrojony | – | omija wszystko powyżej: 100 % = pełny DShot (2000 µs) |

Poza FC: ESC AM32 mają własne ustawienia (odcięcie przy niskim napięciu, limit prądu, moc rozruchu). Odcięcie przy
spadku napięcia pakietu wygląda jak „za słaby silnik” albo nagłe zatrzymanie jednego z nich: sprawdź w konfiguratorze AM32.

## Wszystkie ograniczenia autopilota (spis)

Wartości z FC pianki (`params/snapshots/pianka.param`, 2026-12); „repo” = ustawione w naszych plikach, reszta to
domyślne ArduPlane 4.7.1. Kąty w stopniach, prędkości obrotu w °/s.

| Obszar | Parametr | Wartość | Skąd | Co ogranicza |
|---|---|---|---|---|
| **zawis: kąty** | `Q_A_ANGLE_MAX` | 30° | domyślne | maks. przechylenie osi ciągu z drążka i od autopilota |
| | `Q_LOIT_ANG_MAX` | 15° | domyślne | maks. przechylenie w QLOITER |
| | `Q_A_ANG_LIM_TC` | 1 | domyślne | jak szybko kąt jest ograniczany przy braku ciągu |
| **zawis: obroty** | `Q_A_RATE_R_MAX` / `P_MAX` / `Y_MAX` | 75 / 75 / 75 °/s | domyślne | maks. prędkość obrotu, którą zadaje regulator kąta |
| | `Q_A_ACC_R_MAX` / `P_MAX` / `Y_MAX` | 300 / 300 / 100 | domyślne | maks. przyspieszenie kątowe (płynność odpowiedzi) |
| | `Q_ACRO_YAW_RATE` | 90 °/s | domyślne | kurs z drążka |
| | `Q_A_RAT_RLL_SMAX` / `PIT_SMAX` / `YAW_SMAX` | 50 | domyślne | **ogranicznik szybkości zmian wyjścia regulatora**: gdy wyjście zaczyna drgać szybciej, P+D jest automatycznie zmniejszane (ochrona przed oscylacją ogona) |
| | `Q_A_RAT_RLL_IMAX` / `PIT_IMAX` | 0,5 | domyślne | maks. całka regulatora |
| **zawis: pion** | `Q_PILOT_SPD_UP` / `Q_PILOT_SPD_DN` | 2,5 / (= w górę) m/s | domyślne | wznoszenie / opadanie z drążka gazu |
| | `Q_PILOT_ACCEL_Z` | 2,5 m/s² | domyślne | przyspieszenie pionowe z drążka |
| | `Q_LAND_FINAL_SPD` / `Q_LAND_FINAL_ALT` | 0,5 m/s / 6 m | domyślne | opadanie na końcu lądowania |
| **zawis: poziom** | `Q_LOIT_SPEED_MS` / `Q_WP_SPD` | 5 / 5 m/s | domyślne | prędkość w QLOITER / przy powrocie VTOL |
| | `Q_WP_SPD_UP` / `Q_WP_SPD_DN` | 2,5 / 1,5 m/s | domyślne | pion w trybach automatycznych VTOL |
| **silniki** | `Q_M_SPIN_MAX` / `Q_M_SPIN_MIN` / `Q_M_SPIN_ARM` | 0,95 / 0,15 / 0,10 | domyślne | zakres wyjścia na silniki w trybach VTOL |
| | `Q_A_THR_MIX_MAX` | 0,5 | domyślne | przy pełnym gazie sterowanie ma pierwszeństwo przed ciągiem |
| | `Q_M_SPOOL_TIME` | 0,25 s | domyślne | rozkręcenie po uzbrojeniu |
| | `Q_TAILSIT_MIN_VO` | 12 m/s | repo | **minimalny** gaz w zawisie (strumień na ogonie) |
| | `THR_MAX` / `THR_MIN` / `THR_SLEWRATE` | 100 / 0 / 100 %/s | domyślne | gaz w locie poziomym (pełny w ok. 1 s) |
| **ogon (serwa)** | `SERVO5/6_MIN/MAX` | TRIM ±149 µs = ±20° | repo (płatowiec) | zakres pracy regulatorów |
| | łatka `0005` | TRIM ±185 µs = ±25° | firmware | twardy limit, nie do obejścia parametrem |
| | `SERVO_TAIL_SLEW` | 0 (wył.) | firmware `0006` | limit prędkości serw, wyłączony (patrz `docs/firmware.md`) |
| | `Q_TAILSIT_VT_R_P` / `VT_P_P` / `VT_Y_P` | 2 / 2 / 1 | repo / domyślne | ile wyjścia regulatora zawisu idzie na ogon |
| | `Q_TAILSIT_GSCMIN` / `GSCMAX` | 0,4 / 2 | domyślne | skalowanie wzmocnień ze strumienia śmigieł |
| **lot poziomy: kąty** | `ROLL_LIMIT_DEG` | 30° | repo | przechył |
| | `PTCH_LIM_MAX_DEG` / `PTCH_LIM_MIN_DEG` | 30 / −30° | domyślne | pochylenie |
| | `RLL2SRV_RMAX` / `PTCH2SRV_RMAX_UP/DN` | 75 / 0 (bez limitu) °/s | repo / domyślne | prędkość obrotu |
| | `RLL_RATE_SMAX` / `PTCH_RATE_SMAX` | 150 / 150 | domyślne | ogranicznik oscylacji regulatora |
| | `TECS_PITCH_MAX` / `TECS_PITCH_MIN` | 15 / 0 (= `PTCH_LIM`) ° | domyślne | pochylenie w trybach z automatycznym gazem |
| **lot poziomy: prędkości** | `AIRSPEED_MIN` / `CRUISE` / `MAX` | 16 / 18 / 21 m/s | repo | zakres prędkości (TECS) |
| | `TECS_CLMB_MAX` / `TECS_SINK_MAX` | 5 / 5 m/s | domyślne | wznoszenie / opadanie |
| | `FBWB_CLIMB_RATE` | 2 m/s | domyślne | FBWB |
| **przejścia** | `Q_ASSIST_SPEED` / `Q_ASSIST_ANGLE` | 13 m/s / 30° | repo / domyślne | silniki pomagają w locie poziomym poniżej / przy dużym kącie |
| | `Q_TAILSIT_ANGLE` / `ANG_VT` | 45 / 80° | domyślne / repo | koniec przejścia do lotu poziomego / do zawisu |
| | `Q_TAILSIT_RAT_FW` / `RAT_VT` | 18 / 30 °/s | domyślne / repo | szybkość obrotu w przejściach |
| | `Q_TRANSITION_MS` | 2000 ms | domyślne | czas przejścia |
| **wysokość / obszar** | `RTL_ALTITUDE` / `Q_RTL_ALT` | 60 / 15 m | repo / domyślne | powrót do domu |
| | `FENCE_ENABLE` | 0 (wył.) | domyślne | **brak płotu** (wysokość 100 m, promień 300 m tylko gdyby był włączony) |
| **bezpieczeństwo** | `Q_OPTIONS` bit 18 | uzbrajanie tylko w VTOL | repo | |
| | `BATT_ARM_VOLT` / `LOW_VOLT` / `CRT_VOLT` | 11,4 / 10,5 / 9,9 V | repo | uzbrajanie / RTL / RTL |
| | `FS_LONG_TIMEOUT` | 5 s | repo | utrata RC → RTL (w VTOL QRTL) |

## Co ogranicza (z modelu)

1. **Zawis jest niestabilny sam z siebie.** Ogon jest 0,47 m pod środkiem ciężkości i siedzi w strumieniu śmigieł.
   Gdy samolot zaczyna przesuwać się w bok, płetwy i statecznik przechylają oś ciągu w stronę ruchu, jak lotkę rzuconą
   bokiem. Daje to ok. 0,3 N·m na każdy m/s ruchu względem powietrza. Ster i różnica ciągu dają razem ok. 2,8 N·m, więc
   w modelu granica to ok. 8–9 m/s wiatru w zawisie. Regulator musi być szybki: przy zbyt małych wzmocnieniach samolot
   się przewraca.
2. **QAUTOTUNE przewrócił model** w przechyle i w pochyleniu. Na czas pomiaru obniża wzmocnienia, a ten płatowiec
   wtedy od razu ucieka. Na prawdziwym samolocie stroić ręcznie (niżej). Autotune kursu nie był testowany.
3. **Wąska podstawa.** W osi pochylenia stopy mają tylko ±70 mm (wysokość płetw 140 mm), a środek ciężkości jest
   ok. 0,52 m nad ziemią. Samolot przewraca się już przy 7,5° przechylenia.
4. **Zaklinowanie skrzydła 2,9°** (z CAD; znak przyjęty). Skrzydło w strumieniu daje w zawisie ok. 1,3 N siły w bok.
   Żeby stać w miejscu, samolot musi się pochylić o ok. 5,4°, więc przy dotyku ziemi przekracza 7,5° i się przewraca.
   Ta sama siła przechyla go na stopach tuż przed oderwaniem. Software tego nie obejdzie: siłę w bok równoważy tylko
   przechylenie osi ciągu. Wyjścia mechaniczne: skrzydło z zaklinowaniem 0° względem osi silników albo szersze nogi
   w osi pochylenia (±150 mm daje ok. 16°).
5. **Statecznik przeciąga się przy ok. 12°**, a gimbal wychyla do 20°. Ograniczenie zakresu serwa do 12° pomaga
   w zawisie, ale psuje powrót do zawisu (wtedy pełny zakres jest potrzebny), więc zakres zostaje pełny.

## Pierwsze loty

1. Firmware z łatkami: `firmware/build.sh board`, potem `params/baseline.param`, `params/tailsitter.param`, profil.
2. Nadajnik: AETR bez miksera (CH1 przechył, CH4 kurs). Kierunki śmigieł jak w `docs/wiring.md` (lewe przeciwnie
   do wskazówek zegara patrząc od tyłu), inaczej zmień znak `Q_TAILSIT_DTYAW`. Sprawdź na stole bez śmigieł,
   uzbrojony w QHOVER, gaz ok. 1/3: drążek kursu w prawo, prawy silnik przyspiesza.
3. Pierwszy zawis nisko (1–2 m) w QHOVER, bez wiatru. Patrz na kołysanie w pochyleniu: jeśli jest, zmniejsz
   `Q_TAILSIT_VT_P_P`; jeśli samolot „pływa” i ucieka, zwiększ.
4. Potem QLOITER, a przejścia dopiero na ≥ 40 m (powrót wznosi samolot o ok. 20 m).
5. Lądowanie w QLAND. Do czasu zmiany zaklinowania albo podstawy licz się z przewróceniem przy dotyku (model).

## Symulacja

`VTOL=1 sim/run_sitl.sh pilot` uruchamia tailsittera: ładuje `params/tailsitter.param` i stawia model na ogonie.
Testy SITL (`pytest -m sitl`) latają jeszcze w starym układzie (start z kół), do przeniesienia na VTOL; `groundtest` ma już wersję dla tailsittera (`-k groundtest_passes_on_tailsitter`).
