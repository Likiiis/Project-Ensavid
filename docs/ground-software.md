# Oprogramowanie naziemne

## Stacja naziemna: propozycje (Linux)

| Program | Rola | Uwagi |
|---|---|---|
| **QGroundControl** | główna stacja: mapa, misje, parametry, kalibracje | natywnie na Linux (AppImage). Z ELRS: UDP 14550 łączy się samo; po USB do Pocket na Linux nie zaznaczaj *Force DTR Low* |
| **MAVProxy** | konsola + rozdzielacz MAVLink | Python, natywnie na Linux; pozwala podłączyć naraz QGC i własne skrypty do jednego łącza ELRS |
| **Mission Planner** | najpełniejsza stacja dla ArduPilota | program dla Windows; na Linux przez Mono działa częściowo. Gdy potrzebna konkretna funkcja (np. niektóre kalibracje), maszyna wirtualna z Windows |
| **`ensavid`** (to repo) | preflight, porównanie i wgrywanie parametrów z repo, status | uzupełnia stację naziemną, nie zastępuje jej |

Proponowany zestaw: **QGroundControl + `ensavid`**, a MAVProxy wtedy, gdy przez ELRS ma działać jednocześnie QGC i skrypt:
```
mavproxy.py --master=udpin:0.0.0.0:14550 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14552
# QGC: UDP 14551,  ensavid: --link udpin:0.0.0.0:14552
```

## `ensavid`: instalacja

```
python3 -m venv .venv && . .venv/bin/activate && pip install -e '.[dev]'
```

## Windows

Narzędzie `ensavid` działa też na Windowsie. Nie działają tylko rzeczy linuksowe: budowanie firmware
(`firmware/build.sh`), symulacja (`sim/`) i `tools/check.sh` (do nich WSL albo Linux).

1. Zainstaluj **Python 3.10+** z python.org (przy instalacji zaznacz *Add python.exe to PATH*) i **Git for Windows**.
2. W PowerShellu:
   ```
   git clone https://github.com/Likiiis/Project-Ensavid.git
   cd Project-Ensavid
   py -m venv .venv
   .venv\Scripts\Activate.ps1
   pip install -e .
   ```
   Jeśli PowerShell nie pozwala uruchomić `Activate.ps1`: `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`
   (jednorazowo), albo w zwykłym `cmd`: `.venv\Scripts\activate.bat`.
3. W każdym nowym oknie: `cd Project-Ensavid` i `.venv\Scripts\Activate.ps1` (na początku linii pojawi się `(.venv)`).
4. Polecenia jak na Linuksie, `--link usb` sam znajdzie port COM z ArduPilotem:
   `python -m ensavid.gcs.cli --link usb status`. Gdyby nie znalazł: `--link COM5` (numer portu z Menedżera urządzeń,
   *Porty (COM i LPT)*). Port może mieć otwarty tylko jeden program: zamknij QGroundControl.
5. Firmware: plik `arduplane.apj` (zbudowany na Linuksie albo przesłany) wgrywa się w QGroundControl:
   *Vehicle Setup → Firmware*, podłącz USB, *ArduPilot → Advanced settings → Custom firmware file*.
   Bez wybrania *Custom firmware file* QGC ściąga oficjalny firmware bez naszych łatek.

## Polecenia

| Polecenie | Co robi |
|---|---|
| `ensavid --link usb preflight` | automatyczna kontrola przed lotem, kod wyjścia 1 przy błędzie |
| `ensavid --link usb params diff [--profile pilot\|laptop]` | różnice między FC a `baseline.param` + warstwami z `params/*.param` (`tailsitter.param`) + płatowcem z `params/airframes/` + profilem (profil wykrywa sam z `SERIAL1_PROTOCOL`, płatowiec z wartości na FC albo `--airframe`) |
| `ensavid --link usb --airframe aero params push --profile pilot` | wybór płatowca (`pianka`, `aero`): opcja przed nazwą polecenia, albo zmienna `ENSAVID_AIRFRAME`. Bez niej narzędzie bierze płatowiec, do którego FC już pasuje, a gdy nie pasuje do żadnego, pyta |
| `ensavid --link usb params save params/snapshots/pianka.param` | zapisuje wszystkie parametry FC (razem z kalibracjami akcelerometru, kompasu, radia) do pliku; kopia zapasowa przed zmianą płatowca albo firmware |
| `ensavid --link usb params push --profile laptop` | wgrywa tylko różniące się parametry, po potwierdzeniu; odmawia, gdy samolot jest uzbrojony. Na świeżym firmware powtórz po restarcie FC: parametry `Q_*` pojawiają się dopiero po `Q_ENABLE`, a `Q_TAILSIT_*` po `Q_TAILSIT_ENABLE` |
| `ensavid --link elrs status --watch` | status co sekundę: tryb, wysokość, prędkość, GPS, bateria, RSSI |
| `ensavid --link elrs mission upload plik.waypoints` | wgrywa misję (format QGC WPL 110, jak zapisuje QGroundControl / Mission Planner) i sprawdza ją odczytem |
| `ensavid --link elrs mission download plik.waypoints` / `mission clear` | pobiera / czyści misję |
| `ensavid --link elrs mode AUTO` | zmiana trybu (FBWA, AUTO, RTL, LOITER, GUIDED, …) |
| `ensavid --link elrs goto LAT LON ALT` | „leć tutaj” w GUIDED (wysokość względem startu) |
| `ensavid --link elrs arm` / `disarm` | uzbrojenie (pyta o potwierdzenie) / rozbrojenie (odmawia w ruchu bez `--force`) |
| `ensavid --link usb params get RC2_REVERSED` / `params set RC2_REVERSED 1` | odczyt jednego lub kilku parametrów i zapis jednego (odmawia, gdy samolot jest uzbrojony, i gdy zakres serw ogona wyszedłby poza ±25°), bez szukania w QGC |
| `ensavid --link usb groundtest` | asystent testów na ziemi (śmigła zdjęte): prowadzi krok po kroku i sprawdza wynik na danych z FC |
| `ensavid --link usb gnss` | czy moduł GPS/kompas jest wykryty: przez 10 s (`--time`) pokazuje fix i liczbę satelitów, sprawdza `GPS1_TYPE`/`SERIAL3_PROTOCOL` i obecność kompasu, podpowiada, co sprawdzić (bateria, bo moduł jest na padzie `5V`; skrzyżowane TX/RX; I²C). Przy wgranej warstwie `no-gnss` GPS jest wyłączony: najpierw `params set GPS1_TYPE 1` i `COMPASS_ENABLE 1`, restart FC |
| `ensavid --link usb modes` | przełącznik trybów: `FLTMODE1..6`, na żywo PWM kanału trybów (`FLTMODE_CH`), który slot FLTMODE z niego wychodzi (progi ArduPlane 1230/1360/1490/1620/1749) i jaki tryb zgłasza FC. Przestaw przełącznik przez wszystkie pozycje (`--time`, domyślnie 20 s) |
| `ensavid --link usb sdcard` | karta SD: czy logger jest zdrowy (`SYS_STATUS`), lista logów na karcie i test zapisu: na kilka sekund włącza `LOG_DISARMED`, sprawdza, czy powstał lub urósł log, i przywraca parametr. Zostaje krótki log testowy. `--no-write` tylko sprawdza stan. Wymaga `LOG_BACKEND_TYPE 1` w pliku płatowca |
| `ensavid --link usb magcal 0` | szybka kalibracja kompasu z GPS (`MAV_CMD_FIXED_MAG_CAL_YAW`): samolot poziomo, nos w podanym kierunku (0 = północ); najpierw sprawdza, czy jest 3D fix, bez którego FC odrzuca komendę (`Mag: no position available`) |
| `ensavid --link usb orient` | orientacja płytki FC z grawitacji: samolot leży poziomo jak w locie, potem stoi na ogonie; wylicza `AHRS_ORIENTATION` (dowolny obrót o 90°/45° z ArduPilota) i podaje komendę. Po zmianie: restart FC, kalibracja akcelerometru, Level Horizon i kompas. Wartość trzeba też wpisać do `baseline.param`, bo inaczej `params push` ją cofnie |
| `ensavid --link usb servotrim 5 1650` | przesuwa środek serwa ogona (5 pochylenie, 6 kurs): `SERVOn_TRIM` i `MIN/MAX` = TRIM ∓149 µs (±20°) razem, więc nie wychodzi poza twardy limit ±25°. Wartości trzeba potem wpisać do `baseline.param` |
| `ensavid --link usb servotest` | test serw ogona bez uzbrajania: przełącza na MANUAL (drążki idą prosto na ogon), przez 20 s (`--time`) pokazuje na żywo drążek → wyjście M5 (ster wysokości) i M6 (ster kierunku), na końcu ocenia zakres ruchu i przywraca poprzedni tryb. Ostrzega, gdy nie ma baterii: szyna serw jest zasilana z BEC, nie z USB |
| `ensavid --link usb motortest right 15` | test jednego silnika bez uzbrajania (śmigła zdjęte; `right`/`left`, 1–100 %, powyżej 30 % trzeba dodatkowo wpisać `FULL`; `--time` s). Odczytuje wyjścia FC w trakcie testu. Jeśli testowane wyjście ma zadaną wartość, a silnik stoi, problem jest za FC: zasilanie ESC, przewód sygnałowy, protokół. Rozpoznaje też firmware bez łatki `0004` |
| `ensavid --link usb motortest both 100` | oba silniki naraz (silnik 5 w teście tailsittera, łatka `0004`), np. pomiar ciągu całego napędu na wadze: samolot przymocowany, śmigła założone, nikt w płaszczyźnie śmigieł |
| `ensavid log 00000012.BIN` | analiza logu po locie (bez połączenia z samolotem), kod wyjścia 1 przy poważnym problemie |

Łącza (`--link`): `usb` (`/dev/ttyACM0`), `elrs` (UDP 14550 z Backpacka Pocket, profil laptop), `sitl`, `sitl-elrs`
albo dowolny adres pymavlink (np. `/dev/ttyACM1`, `udpin:0.0.0.0:14552`). Dla SITL dodaj `--sim`, żeby oczekiwane były też
różnice z `sim/sitl.param`.

Pady `5V` FC nie są zasilane z USB: do `preflight` przez USB podłącz akumulator, inaczej GPS, pitot i odbiornik nie ruszą.

### Co sprawdza `preflight`

| Test | Błąd, gdy |
|---|---|
| firmware | wersja ArduPlane ≠ `ardupilot.version` |
| vehicle, disarmed | to nie samolot albo jest uzbrojony |
| profile | `SERIAL1_PROTOCOL` nie pasuje do profilu, albo łączysz się przez ELRS, a FC ma profil pilot |
| parameters | jakikolwiek parametr różni się od repo |
| firmware features | parametru z repo nie ma w firmware (na SITL tylko ostrzeżenie: brak DShot w SITL) |
| gps, ekf | brak fixu 3D (ostrzeżenie poniżej 6 satelitów), EKF niegotowy |
| battery | napięcie poniżej `BATT_ARM_VOLT` (ostrzeżenie w zakresie +0,3 V) |
| prearm | testy przed uzbrojeniem ArduPilota nie przechodzą (z treścią komunikatów `PreArm`) |
| airspeed | ostrzeżenie, gdy na ziemi pitot pokazuje ≥ 3 m/s |
| rc | mniej niż 6 kanałów; ostrzeżenie, gdy przełącznik uzbrajania CH5 jest w górze |

## Płatowce (`params/airframes/`)

Wszystko, co zależy od konkretnego egzemplarza, a nie od projektu, jest w osobnym pliku płatowca: montaż FC
(`AHRS_ORIENTATION`, z `ensavid orient`), środki i zakres serw ogona (z `ensavid servotrim`), magistrala pitota
(`ARSPD_BUS`) i logowanie (`LOG_BACKEND_TYPE`, karta SD albo jej brak). Każdy plik płatowca ustawia te same parametry
(`tools/check_params.py` to sprawdza), więc zmiana płatowca nadpisuje wszystkie.

| Płatowiec | Co to jest |
|---|---|
| `pianka` | piankowy płatowiec testowy z listopada 2026: wartości zmierzone na stole (FC strzałką do ogona, serwa 1575/1650, pitot na złączu I2C, bez karty SD) |
| `aero` | docelowy płatowiec (model z CAD w `sim/airframe.json`), jeszcze niezbudowany: wartości startowe do zmierzenia tak samo jak w `pianka` |

Kalibracje (akcelerometr, kompas, radio) są tylko na FC, nie w repo. Przed przeniesieniem FC do innego płatowca zrób
kopię: `ensavid --link usb params save params/snapshots/<nazwa>.param`. Po przeniesieniu: `--airframe aero params push`,
`orient`, `servotrim`, kalibracje, a zmierzone wartości wpisz do `params/airframes/aero.param`.

## Typowe użycie

1. Zmiana profilu: `ensavid --link usb params push --profile laptop`, restart FC, *Link Mode* w Pocket (patrz `docs/control-modes.md`).
2. Przed każdym lotem: `ensavid --link usb preflight` (albo `--link elrs` w profilu laptop).
3. W locie (profil laptop): QGroundControl po UDP; `ensavid status --watch` przez rozdzielacz MAVProxy.
4. Misja z laptopa (profil laptop, pilot z Pocket w gotowości na CH6):
   `ensavid --link elrs mission upload trasa.waypoints`, uzbrojenie przełącznikiem CH5, `ensavid --link elrs mode AUTO`.
   Przykładowa misja dla symulacji: `sim/missions/box.waypoints` (start, trzy punkty, RTL). Sprawdzona w `pytest -m sitl -k mission`.

## Po locie: `ensavid log`

Log zapisuje się na karcie SD FC (`APM/LOGS/*.BIN`, tylko gdy samolot był uzbrojony). Wyjmij kartę albo pobierz log
w QGroundControl i uruchom `ensavid log plik.BIN`. Raport liczy tylko odcinki, w których samolot faktycznie leciał
(prędkość > 7 m/s i ponad 3 m nad miejscem startu), żeby rozbieg nie psuł wyników.

| Sekcja | Co mówi | Kiedy ostrzega |
|---|---|---|
| roll tracking | jak przechył nadąża za zadanym w trybach stabilizowanych: **czy sterowanie samym ogonem wystarcza** | błąd RMS ≥ 5° (WARN), ≥ 10° (BAD) |
| actuators | jak często serwa ogona dobijają do krańców (brak zapasu sterowania), rozdział gazu lewy/prawy, pełny gaz | serwo > 10 % czasu na krańcu |
| battery | min. napięcie (surowe i spoczynkowe), max prąd, zużyte mAh, opór pakietu oszacowany przez ArduPilota | prąd > 60 A (limit ciągły czujnika FC), > 104 A (szczyt), napięcie spoczynkowe < `BATT_CRT_VOLT` |
| vibration | wibracje IMU, przesterowania akcelerometru | > 30 m/s² (WARN), > 60 m/s² lub przesterowania (BAD) |
| gps | min. satelitów, max HDOP, utrata fixu | utrata fixu 3D w locie |
| airspeed | zakres prędkości w locie | spadek poniżej `AIRSPEED_MIN` |
| events | zmiany trybów, failsafe'y (`ERR`), ważne komunikaty | każdy failsafe |

Przykład z symulacji (model z szacunkowymi danymi): `roll tracking rms error 8.2 deg` → WARN. Przechył przez ogon działa, ale nadąża
z opóźnieniem i oscyluje przy starcie. Na prawdziwym płatowcu to pierwsza rzecz do sprawdzenia po locie.

## Pierwsze uruchomienie: `ensavid --link usb groundtest`

**Śmigła zdjęte.** Akumulator podłączony (pady 5 V nie są zasilane z USB), nadajnik włączony. Asystent wydaje polecenie,
czeka na Enter i mierzy reakcję FC. Pojedyncze kroki: `--only sticks,modes`.

| Krok | Polecenie dla pilota | Co sprawdza automatycznie |
|---|---|---|
| link | – | samolot rozbrojony, profil rozpoznany |
| rc | – | co najmniej 6 kanałów RC |
| sticks | drążek roll w prawo, pitch do siebie, gaz góra/dół | roll trafia na **CH4** (nie CH1), kierunki zgodne z tym, jak ArduPlane czyta kanał (`RCn_REVERSED`), drążki na środku czytają się jako `RCn_TRIM` (inaczej ogon stoi wychylony przy puszczonym drążku) |
| modes | przełącznik trybów dół / środek / góra | MANUAL / FBWA / RTL zgodnie z `FLTMODEn` |
| surfaces | w FBWA: drążki, potem samolot nosem w dół i lewym skrzydłem w dół | serwa ogona reagują; **AHRS widzi przechylenie we właściwą stronę** (orientacja płytki); FBWA kontruje pochylenie nosa tym samym kierunkiem serwa co drążek. O fizycznym kierunku ogona decyduje pilot (pytanie tak/nie) |
| arm | przełącznik uzbrajania góra / dół (po potwierdzeniu zdjęcia śmigieł) | uzbraja i rozbraja; przy odmowie pokazuje komunikaty `PreArm` |
| thrust | uzbrojony, MANUAL, pół gazu, roll w prawo | lewy silnik szybciej niż prawy (różnicowy ciąg; wyjścia silników z `SERVOn_FUNCTION` 73/74) |
| failsafe | wyłącz / włącz nadajnik (profil pilot) | failsafe zgłoszony w ciągu 6 s, RC wraca |

Uwaga dla osi yaw: przy `RUDDER_ONLY` ster kierunku w FBWA łączy koordynację zakrętu (na postoju bardzo silną) z wyrównaniem przechyłu,
więc reakcja ogona na przechylenie samolotu na stole bywa mała lub odwrotna. Asystent ją tylko pokazuje, a orientację sprawdza przez AHRS.
Przebieg zweryfikowany w SITL ze skryptowym „pilotem” (`pytest -m sitl -k groundtest`), łącznie z wykryciem odwróconego kanału pitch.

**Tailsitter** (`Q_TAILSIT_ENABLE` 1, czyli z `params/tailsitter.param`) asystent rozpoznaje sam. Różnice:

| Krok | Na tailsitterze |
|---|---|
| sticks | układ AETR: roll na **CH1** |
| modes | dół QHOVER, środek FBWA, góra RTL. Na stole przy domu ArduPlane od razu przechodzi z RTL w QRTL, to też jest zaliczone |
| surfaces | samolot **leży poziomo, jak w locie**; reszta jak wyżej |
| arm | samolot **stoi na ogonie**, uzbrajanie w QHOVER |
| thrust | stoi na ogonie, QHOVER, pół gazu, **drążek kursu (CH4) w prawo → prawy silnik szybciej** (przy `Q_TAILSIT_DTYAW` +1; przy −1, jak w aero, lewy) (kurs w zawisie przez różnicę ciągu, łatka `0003`, `Q_TAILSIT_DTYAW`). Przy `Q_TAILSIT_DTYAW` 0 krok od razu nie przechodzi |

Sprawdzone w SITL na modelu stojącym na ogonie (`VTOL=1`, „ręka” trzyma model poziomo albo pionowo): wszystkie kroki
przechodzą, kurs w prawo daje prawemu silnikowi ok. +240 µs względem lewego.
