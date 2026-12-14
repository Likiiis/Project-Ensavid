# Własny firmware

Firmware to ArduPlane w przypiętej wersji (`ardupilot.version`, teraz 4.7.1) z łatkami z `firmware/patches/`.
Te same łatki trafiają do SITL, więc symulacja testuje dokładnie ten kod, który poleci.

## Budowanie (Linux)

```
. .venv/bin/activate              # zależności z docs/simulation.md
firmware/build.sh board           # MatekF405-Wing
firmware/build.sh sitl            # symulacja
```

Skrypt klonuje ArduPilot `Plane-4.7.1` do `.cache/ardupilot` (przy pierwszym użyciu), cofa ręczne zmiany w tym drzewie,
nakłada łatki po kolei i buduje. Toolchain ARM (gcc 10-2020-q4, ten sam co w instrukcji ArduPilota) pobiera się sam do `.cache/toolchain` i jest używany
zawsze, także gdy system ma własny `arm-none-eabi-gcc` (Fedora 44 ma GCC 15, nietestowany na tej płytce). Systemowy kompilator
tylko świadomie: `ARM_GCC=system firmware/build.sh board`. Wersja kompilatora trafia do `BUILD_INFO.txt`.

Zweryfikowane: build 4.7.1 + łatki 0001–0007 na MatekF405-Wing zajmuje 933 476 B flasha, **wolne 49 556 B** (stan z 2026-12-14).
Każda kolejna łatka zjada ten zapas; przy braku miejsca trzeba wyłączać funkcje (custom build / `hwdef`).

Wynik: `.cache/firmware-out/`
- `arduplane_with_bl.hex`: pierwsze wgranie przez DFU (BOOT + USB),
- `arduplane.apj`: kolejne aktualizacje z QGroundControl / Mission Planner,
- `BUILD_INFO.txt`: wersja, lista łatek, sumy SHA-256.

## Łatki

| Plik | Co robi | Domyślnie |
|---|---|---|
| `0001-plane-roll-dt-gain.patch` | nowy parametr `ROLL_DT_GAIN` (0–100 %): wyjście regulatora przechyłu dokładane do rozdziału gazu lewy/prawy, niezależnie od `RUDD_DT_GAIN` (który idzie tylko od steru) | 0, czyli bez zmiany zachowania |
| `0002-waf-gcc16-warnings.patch` | tylko system budowania: na GCC 16.2+ (np. Fedora 44) trzy znane fałszywe ostrzeżenia (`maybe-uninitialized`, `format-truncation`, `array-bounds`) zostają ostrzeżeniami, jak w 4.7.1 dla GCC 14.0–16.1; bez tego build SITL staje na `AC_PID.cpp` | kod wynikowy bez zmian; build płytki (gcc-arm 10) nie jest dotknięty |
| `0003-tailsitter-yaw-diff-thrust.patch` | tailsitter: `Q_TAILSIT_DTYAW` (−1…1) kieruje wyjście kursu VTOL na różnicę ciągu silników, `Q_TAILSIT_DTYRUD` (0…2) dokłada ster, który znosi uboczny przechył tej różnicy | 0, czyli bez zmiany zachowania |
| `0004-tailsitter-motor-test.patch` | poprawka błędu: test silników z QGC/Mission Planner (*Motors*) działa na tailsitterze | dotyczy tylko trwającego testu silników |
| `0005-tail-servo-hard-limit.patch` | twardy limit serw ogona: wyjścia ster wysokości (19) i kierunku (21) nigdy dalej niż ±185 µs (±25° przy serwie 270°) od `SERVOn_TRIM` | zawsze włączone, bez parametru |
| `0006-tail-servo-slew-limit.patch` | nowy parametr `SERVO_TAIL_SLEW` (°/s): maksymalna prędkość serw ogona, ochrona gimbala przed szarpnięciami | 0, czyli bez zmiany zachowania |
| `0007-motor-output-ceiling.patch` | twardy sufit na silnik: wyjścia gazu lewy (73) i prawy (74) nigdy powyżej własnego `SERVOn_MAX`, w każdym trybie (sam `SERVOn_MAX` nie działał w VTOL, w locie poziomym tailsittera ani w teście silników, bo te ścieżki piszą PWM z `Q_M_PWM_MIN/MAX`). Przy DShot 2000 µs = 100 %, więc `SERVO2_MAX` 1950 = prawy silnik najwyżej 95 % | przy `SERVOn_MAX` 2000 (baseline) bez zmian |

`ROLL_DT_GAIN` pozwala stroić udział silników w skręcie osobno od ogona. Różnica ciągu daje moment yaw, a na tym płatowcu
(skrzydło bez wzniosu, silniki tuż przed skrzydłem) także przechył: przez strumień śmigła na skrzydle i moment reakcyjny śmigieł.
W SITL na modelu z CAD poprawia śledzenie przechyłu z 6,1° do 5,3° RMS przy dostrojonych wzmocnieniach, czyli niewiele:
do pierwszych lotów wystarcza oficjalne 4.7.1 (`docs/simulation.md`).
Działa tylko na własnym firmware. Parametru nie ma w plikach `params/`, bo `tools/check_params.py` sprawdza je względem
oficjalnej wersji 4.7.1; ustaw go ręcznie po wgraniu własnego firmware (zacznij od 0, zwiększaj w locie FBWA).
Sprawdzony testem `pytest -m sitl -k roll_dt`.

### Kurs w zawisie (`0003`)

W zawisie tailsittera kurs to obrót wokół osi ciągu. Oficjalny ArduPilot wysyła wyjście kursu na lotki lub elevony
w strumieniu śmigieł, a tego samolotu nie mają: obrót wokół osi ciągu dają tylko moment reakcyjny śmigieł
i opływ skrzydła za nimi, czyli różnica ciągu. Bez łatki kurs jest więc niesterowany. Do tego każda różnica ciągu,
której regulator przechyłu VTOL używa do trzymania pionu, obraca samolot dalej. W SITL kręcił się w zawisie o ok. 15°/s
i wchodził w przejście do lotu poziomego już z tą prędkością przechyłu. Raz skończyło się to upadkiem.

`Q_TAILSIT_DTYAW` dodaje wyjście kursu do rozdziału ciągu lewy/prawy. Znak zależy od kierunku obrotu śmigieł:
**+1 dla lewego śmigła obracającego się przeciwnie do wskazówek zegara patrząc od tyłu** (tak jak w `docs/wiring.md`),
−1 dla odwrotnego. Przy odwrotnych kierunkach moment reakcyjny i opływ skrzydła prawie się znoszą i sterowanie kursem
słabnie, więc kierunki z `wiring.md` są tu istotne. Ta sama różnica ciągu przechyla też samolot w osi przechyłu VTOL.
`Q_TAILSIT_DTYRUD` dokłada wtedy ster na płetwach w strumieniu, który ten przechył znosi. 0,87 wyliczono z modelu
(`sim/airframe.json`): tyle wychylenia steru na jednostkę rozdziału ciągu daje taki sam moment przeciwny.

W SITL z `Q_TAILSIT_DTYAW` 1 i `Q_TAILSIT_DTYRUD` 0,87 kurs trzyma się w zawisie w ±5°, a przejścia w obie strony
zaczynają się bez przechyłu. Skuteczność jest mała: przy połowie zakresu rozdziału ciągu ok. 0,16 N·m. Dlatego
`Q_A_RAT_YAW_P` musi być kilka razy większe niż domyślne (szczegóły w `docs/vtol.md`).

### Test silników na tailsitterze (`0004`)

W oficjalnym ArduPlane 4.7.1 (i na masterze, stan z 2026-11) test silników z QGC (*Vehicle Setup → Motors*) nie działa
na tailsitterze. Test ustawia wyjście wybranego silnika na początku pętli wyjść. Samolot jest przy tym rozbrojony,
więc dalszy kod samolotu ustawia gaz lewy i prawy z powrotem na 0. Oba silniki dostają wtedy `SERVOn_MIN`
(domyślnie 1100, czyli 10 % na DShot), niezależnie od wybranego silnika i ustawionego procentu. Łatka ustawia wynik
testu jeszcze raz w `Tailsitter::output()`, już po kodzie samolotu, a drugi silnik na minimum.

W SITL bez łatki oba wyjścia stoją na 1100 przy każdym przycisku. Z łatką przycisk A (prawy silnik) daje na wyjściu 2
dokładnie zadaną wartość (15 % → 1150), a wyjście 1 stoi na 1000. Przycisk C działa odwrotnie. Uzbrajanie i gaz
w QHOVER działają po staremu. Sprawdza to `ensavid motortest` (`docs/ground-software.md`): rozpoznaje też firmware
bez tej łatki.

### Twardy limit serw ogona (`0005`)

Ogon siedzi na gimbalu poruszanym bezpośrednio przez dwa serwa 270° (DIYmore DM 8120MG, 500–2500 µs, czyli 7,4 µs na
stopień). Ponad ok. 25° gimbal i stery wchodzą w kłopoty, a samo `SERVOn_MIN/MAX` może zmienić każdy, kto ma stację
naziemną. Łatka obcina wyjście tuż przed wysłaniem do serwa (`SRV_Channel::output_ch()`) do `SERVOn_TRIM` ±185 µs.
Przez to miejsce przechodzi wszystko: regulatory i miksery w każdym trybie, MANUAL, test serw, przepisanie kanału RC
i skrypty. Wartość jest stała w kodzie, więc żaden parametr jej nie poszerzy. Przesunięcie `SERVOn_TRIM` przesuwa okno,
ale go nie poszerza.

Normalny zakres w `baseline.param` to `SERVOn_TRIM` ±149 µs (±20°), na nim strojono regulatory w SITL. Dodatkowo
`tools/check_params.py` odrzuca pliki z szerszym zakresem niż ±185 µs, a `ensavid params set/push` odmawia zapisu.
W SITL z wymuszonym `SERVO5/6_MIN/MAX` = 500/2500 wyjścia zatrzymują się na 1315–1685 µs.

### Limit prędkości serw ogona (`0006`)

`SERVO_TAIL_SLEW` (°/s serwa 270°, 0 = wyłączony) ogranicza, jak szybko wyjścia steru wysokości i kierunku dochodzą
do celu. Działa po limicie ±25° z `0005`. Ograniczana jest tylko wartość wysyłana do serwa, cel regulatora zostaje.
Na stole w SITL (MANUAL, skok drążka): 400°/s daje zmierzone 405°/s, 100°/s daje 81°/s (przy niskich wartościach
serwo jest trochę wolniejsze od zadanego).

**Zostaje wyłączony (0).** Wyniki w SITL: start z ogona, zawis w turbulencji 1 m/s i wietrze 3 m/s, skoki drążkami,
przejście do FBWA i powrót do zawisu, kilka ziarenek turbulencji:

| `SERVO_TAIL_SLEW` | loty | upadki |
|---|---|---|
| 0 | 4 | 0 |
| 400 | 4 | 2 (przy powrocie do zawisu / zaraz po nim) |
| 300 | 1 | 1 (przy powrocie do zawisu) |
| 200 | 4 | 0 |
| 150, 100 | po 1 | 0 (100: wyraźnie większe wychylenia przy starcie i skokach drążkami) |

Wyniki nie układają się monotonicznie (400 gorzej niż 200), a jedno ziarno turbulencji przewraca model prawie także bez
limitu. Próba jest za mała, żeby wskazać bezpieczną wartość, a każda niezerowa dokłada ryzyko w najtrudniejszym
manewrze (powrót do zawisu potrzebuje pełnego, szybkiego wychylenia ogona). Serwa same robią ok. 400–500°/s.

## Zasady dodawania łatek

- Jedna zmiana = jeden plik `NNNN-opis.patch` z opisem w nagłówku (`git apply` ignoruje tekst przed `diff --git`).
- Zmiana powstaje w `.cache/ardupilot`, potem `git diff > firmware/patches/NNNN-....patch`; `firmware/build.sh` i tak cofa drzewo przed budową.
- Nowe parametry: domyślnie wartość, która nie zmienia zachowania; wolny indeks w grupie parametrów sprawdź w źródłach tej wersji.
- Każda łatka zmieniająca działanie firmware ma test w SITL (łatki samego systemu budowania sprawdza udany build).
- Przy zmianie wersji ArduPilota: podbij `ardupilot.version`, usuń `.cache/ardupilot`, zbuduj; łatki, które się nie nakładają, popraw.
