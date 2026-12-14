# Uruchomienie i pierwszy lot

Kroki mają znaczenie - testy na ziemi ze ZDJĘTYMI śmigłami (patrz incydent w Sopocie)

## 1. FIRMWARE

Pliki dla 4.7.1 (target `MatekF405-Wing`):

- pierwszy raz: `arduplane_with_bl.hex` – przez DFU (przytrzymaj BOOT, podłącz USB), np. STM32CubeProgrammer / dfu-util,
- kolejne aktualizacje: `arduplane.apj` – z Mission Plannera lub QGroundControl (Custom firmware).

## 2. PARAMETRY

1. Wczytaj `params/baseline.param`, potem `params/tailsitter.param` (start z ogona, zawis; patrz `docs/vtol.md`), potem plik
   płatowca z `params/airframes/` (`pianka` albo `aero`: montaż FC, środki serw, magistrala pitota, logowanie), na końcu
   jeden profil z `params/profiles/` (pilot albo laptop, patrz `docs/control-modes.md`). Zapisz, a następnie zrestartuj FC: dopiero
   po restarcie wyjścia 1–2 przechodzą na DShot i regulatory przestają się co 2–3 s restartować z melodią startową.
   Najprościej: `ensavid --link usb --airframe pianka params push --profile pilot` (ładuje wszystkie pliki; `--airframe`
   można pominąć, gdy FC już pasuje do jednego płatowca), restart FC i to samo jeszcze
   raz, aż narzędzie przestanie zgłaszać brakujące parametry (zwykle 3 przebiegi: najpierw pojawia się `Q_*`, potem `Q_TAILSIT_*`).
2. Sprawdź w narzędziu, że `SERIAL1_PROTOCOL` zgadza się z profilem (23 pilot / 2 laptop), CH5 uzbraja, a tryby lotu na CH6 działają zgodnie z komentarzem w pliku.
3. Ustaw `BATT_CAPACITY` (mAh) zgodnie z pakietem.

## 3. KALIBRACJE PRZED LOTEM

- [ ] Akcelerometr (6 pozycji) i poziom (`AHRS_TRIM_X`, `AHRS_TRIM_Y`)
- [ ] Radio (min/max/trym `RCn_*`); sprawdź mapowanie kanałów (roll/pitch/gaz/yaw)
- [ ] Napięcie: porównaj z wielometrem, popraw `BATT_VOLT_MULT`
- [ ] Prąd: porównaj z pomiarami pod obciążeniem, popraw `BATT_AMP_PERVLT`. **Wymagane**: failsafe baterii liczy napięcie z kompensacją spadku (`BATT_FS_VOLTSRC=1`) na podstawie prądu 
- [ ] Kompas M10Q-5883: kalibracja, `COMPASS_ORIENT` zgodnie ze strzałką modułu, wiatr/silniki OFF

## 4. GROUND TESTS

### Bez modułu GPS/kompasu (tylko na stole, śmigła zdjęte)

Do testów silników, ogona i uzbrajania, zanim GPS z kompasem działa:
```
python -m ensavid.gcs.cli --link usb params push --profile pilot --extra params/bench/no-gnss.param
```
Potem restart FC. Wyłącza GPS i kompas, EKF3 liczy bez pozycji i kursu, pomija tylko test GPS przed uzbrojeniem
(`params/bench/no-gnss.param`). Uzbrajanie: CH6 w górze (QHOVER), gaz na dole, CH5. Na ziemi silniki stoją na biegu
jałowym, dopóki drążek gazu nie przekroczy ok. 1/3 (sprawdzone w SITL). Kierunki obrotów bez uzbrajania: QGC → *Motors*
(przycisk A prawy silnik, C lewy; B i D to niepodłączone wyjścia 3–4) albo `ensavid --link usb motortest right`
(i `left`). Ta komenda pokazuje też, co FC wystawia na wyjścia. Oba sposoby działają tylko na firmware z łatką `0004`.
Na oficjalnym 4.7.1 oba silniki dostają wtedy `SERVOn_MIN` (10 % na DShot), niezależnie od przycisku
(`docs/firmware.md`). Bateria musi być podłączona: z samego USB ESC nie mają zasilania (`motortest` ostrzega przy
napięciu poniżej 6 V). Sprawdzone na płytce: oba silniki ruszają z `motortest`. **Do lotu nie:** nie ma RTL, QRTL, QLOITER ani misji. Powrót do normalnych ustawień:
ten sam `params push --profile pilot` bez `--extra`, restart FC, `params diff` pokazuje `no differences`.


Większość punktów poniżej przeprowadzi i sprawdzi `ensavid --link usb groundtest` (śmigła zdjęte, patrz `docs/ground-software.md`).

- [ ] Nadajnik (tailsitter): zwykły układ AETR bez miksera, **CH1 roll, CH2 pitch, CH3 gaz, CH4 yaw** (`docs/vtol.md`; stary układ bez zawisu: roll na CH4), **CH5 przełącznik uzbrajania (2-poz.), CH6 przełącznik trybów (3-poz.)**; sprawdź w sofcie, że kanały zgadzają się z `RCMAP_*`. ELRS: ten sam bind phrase w nadajniku i RP1 V2, link działa, odbiornik widoczny na `SERIAL1`, *Link Mode* zgodny z profilem
- [ ] Ogon: ustaw mechaniczne ograniczenia i `SERVO5/6_MIN/MAX/TRIM` **przed** podłączeniem cięgien do pełnego zakresu serw. Odwróć `SERVOn_REVERSED` gdzie trzeba
- [ ] Silniki (BEZ ŚMIGIEŁ): DShot300 działa, oba reagują na gaz dopiero po uzbrojeniu, brak ruchu po rozbrojeniu. Kierunek obrotu każdego silnika (w razie potrzeby ustaw bit wyjścia w `SERVO_BLH_RVMASK`, zmień w AM32 Configurator lub zamień dwie fazy), potem dobierz śmigła tak, żeby **oba silniki dawały ciąg do przodu** (zalecane przeciwbieżne: lewy i prawy w przeciwnych kierunkach)
- [ ] Różnicowy ciąg: w MANUAL wychyl ster kierunku w prawo → prawy silnik zwalnia, lewy przyspiesza (samolot ma skręcać w prawo). Jeśli odwrotnie, zamień funkcje 73/74 między wyjściami 1 i 2 albo ustaw ujemny kierunek steru
- [ ] Pitot: po podłączeniu baterii odczekaj 2–3 min (czujnik 4525 się nagrzewa i zero mu odjeżdża: na zimno 10 m/s na postoju), rurka osłonięta, potem kalibracja w QGC (*Sensors → Airspeed*). Bez wiatru ciśnienie ≈ 0 m/s; dmuchnij w rurkę Pitota (wartość rośnie), zakryj otwór (nie zmienia się samoczynnie). Jeśli sensor się nie wykrywa, zmień `ARSPD_BUS`. Dopiero potem zostaw `ARSPD_USE=1`. Zweryfikować czy TEN punkt to prawda z fizycznym HW. Nigdy nie robiłem z pitotem
- [ ] Failsafe RC: wyłącz nadajnik → FC przechodzi w failsafe (`THR_FAILSAFE`, `FS_SHORT_ACTN`/`FS_LONG_ACTN`). W profilu laptop dodatkowo testy z `docs/control-modes.md` (wygasanie override, utrata laptopa)
- [ ] Failsafe baterii: ustaw tymczasowo `BATT_LOW_VOLT` powyżej bieżącego napięcia i sprawdź reakcję
- [ ] Pre-arm: wszystkie testy przechodzą bez omijania (`ARMING_SKIPCHK=0`), GPS ma fix, home ustawiony
- [ ] Środek ciężkości zgodny z planem producenta płatowca
- [ ] Ustaw `RTL_ALTITUDE` pod miejsce lotów (baseline: 60 m nad home) i ewentualnie fence


### Test lotu poziomego z rzutu (pianka z A2212, bez VTOL)

Pianka z A2212 nie zawiśnie (`docs/hardware.md`), ale do lotu poziomego ciągu ma dosyć. Warstwa
`params/bench/plane-only.param` wyłącza wszystko, co przy rzucie przełączyłoby na silniki pionowe:

```
python -m ensavid.gcs.cli --link usb --airframe pianka params push --profile pilot --extra params/bench/plane-only.param
```

Potem restart FC. Powrót do tailsittera: ten sam `params push` bez `--extra`, restart.

Bez kontroli przed uzbrojeniem: dodatkowo `--extra params/bench/no-prearm.param` (`ARMING_SKIPCHK -1`, działa od razu).
Zostają tylko kontrole obowiązkowe (kalibracja RC, protokoły portów szeregowych), a uzbrojenie dalej wymaga
przełącznika. Pominięte są też zgodność AHRS („DCM Roll/Pitch inconsistent”: uzbrajaj leżąc poziomo i nieruchomo)
i karta SD („No SD card”, „Logging failed”). Nic wtedy nie zatrzyma uzbrojenia bez fixa GPS, z rozjechanym kompasem,
słabą baterią albo bez karty SD: przeczytaj komunikaty „PreArm:” (`ensavid preflight`) i tak przed każdym lotem.

| Zmiana | Po co |
|---|---|
| `Q_ASSIST_SPEED -1` | rzut przy ok. 10–12 m/s jest poniżej 13 m/s: wspomaganie oddałoby samolot regulatorowi zawisu |
| `Q_RTL_MODE 0` | RTL (przełącznik w dole, failsafe RC i baterii) krąży nad startem jako samolot, bez lądowania pionowego |
| `Q_OPTIONS 32` | uzbrojenie w FBWA (bez bitu 18) |
| przełącznik trybów CH6 (ten sam co QHOVER/FBWA/RTL): góra MANUAL (zamiast QHOVER), środek FBWA, dół RTL | MANUAL = autopilot wyłączony, drążki idą prosto na stery i silniki. Bez lotek drążek przechylenia w MANUAL nic nie robi: przechylasz **drążkiem odchylenia** (ster kierunku i różnica ciągu). Drążki na środku w MANUAL = ogon na `SERVOn_TRIM`, tu ustawiasz neutrum (`servotrim`). Rzut w FBWA |
| `PTCH_LIM_MAX_DEG 12` | drążek pitch do końca = 12° pochylenia |
| `AIRSPEED_MIN 15`, `AIRSPEED_CRUISE 16`, `TRIM_THROTTLE 68` | przelotowa, przy której zostaje zapas gazu |
| `ROLL_LIMIT_DEG 20`, `RTL_ALTITUDE 40` | łagodniejsze zakręty, mniejsza wysokość RTL |

**Osiągi z modelu** (`python -m ensavid.sim.aero`, geometria z CAD, masa 1,25 kg, ciąg 2 × 4,6–5,5 N, czyli poniżej tego,
co nie uniosło pianki): przeciągnięcie 12,2 m/s, obciążenie skrzydła 77 g/dm² (ciężko jak na rzut z ręki). Na pełnym
gazie wznoszenie 2,5–3,4 m/s przy 15 m/s, czyli tor 10–13°. FBWA trzyma **kąt pochylenia**, nie kąt wznoszenia:
pochylenie = tor + kąt natarcia (ok. 4,5° przy 15 m/s). Pochylenie 15° ustala się przy ok. 14,5–15,5 m/s, tuż nad
przeciągnięciem, dlatego limit 12°. Wznoszenie po torze 15° jest dla tego napędu niedostępne.

**SITL** (`pytest -m sitl -k plane_only`): rzut 12 m/s z 2 m, 10° w górę, pełny gaz, drążek neutralnie 6 s, potem drążek
do końca: 47 m w 20 s przy 12° pochylenia i najmniej 13,6 m/s. Rzut 10 m/s z 1,8 m: samolot dotknął ziemi przed
nabraniem prędkości. Przy pierwszej wersji (zakręt RTL 30° na 100 % gazu) przechylenie narosło do 65° i samolot
wpadł w spiralę: bez lotek przechylenie robi ster kierunku i różnica ciągu, a przy pełnym gazie szybszy silnik nie ma
zapasu. Z ustawieniami powyżej RTL trzyma przechylenie do ok. 25° i wysokość. Model to geometria z CAD (aero), nie
zmierzona pianka.

Procedura:

- [ ] Środek ciężkości jak w planie płatowca. Wszystkie kontrole z tej sekcji przeszły (`groundtest`, kierunki sterów w FBWA:
      przechyl samolot w prawo → ogon ma kontrować; pochyl nosem w dół → ster wysokości w górę)
- [ ] `motortest both 100 --time 5` ze śmigłami, samolot przytrzymany: oba silniki równo, bez „dławienia”
- [ ] Karta microSD (FAT32, MBR, jedna partycja) i `LOG_BACKEND_TYPE 1` (w pliku płatowca), żeby po locie był log; sprawdź `ensavid --link usb sdcard`
- [ ] Pakiet naładowany. Włącz zasilanie i uzbrajaj, **leżąc poziomo** na płasko. Po obróceniu z pozycji stojącej o 90°
      uzbrojenie odmawia przez ok. pół minuty („DCM Roll/Pitch inconsistent”)
- [ ] Tryb FBWA, uzbrojenie, pełny gaz w ręce, rzut **mocny** (ok. 12 m/s), skrzydła poziomo, nos ok. 10° w górę, pod wiatr.
      Drążek pitch neutralnie przez pierwsze 3–5 s: samolot ma nabrać prędkości, dopiero potem drążek do siebie
      (do końca = 12°)
- [ ] Na pełnym gazie bez zakrętów. Skręcaj dopiero po zmniejszeniu gazu do ok. 70 % (lot poziomy przy ok. 16 m/s)
- [ ] Lądowanie: FBWA, gaz zero, pod wiatr, na brzuch; albo RTL (dół przełącznika CH6) i krążenie nad startem

### Aero od zera: firmware, parametry, kalibracje, lot poziomy (A2212)

Aero z A2212 jest cięższe od pianki: przeciągnięcie 13,1 m/s, ciąg do ciężaru ok. 0,65, przy 16 m/s na pełnym gazie
wznosi się tylko ok. 1,65 m/s (tor 6°). Do warstwy `plane-only` dochodzi `plane-only-aero` (pochylenie 8°,
`AIRSPEED_MIN` 16, przelotowa 17). Pianka rozbiła się przy rzucie 7 m/s z nosem 30° w górę: przeciągnięcie, lewe skrzydło
w dół, plecy po 2 s (log 00000004). Aero potrzebuje **co najmniej 14 m/s prędkości względem powietrza przy wypuszczeniu**
(rozbieg i rzut pod wiatr), skrzydła poziomo, nos najwyżej 5° w górę. Bezpieczniej: nowe silniki i start pionowy.

**SITL (aero, 1,45 kg, A2212):** rzut 16 m/s z drążkiem na środku: samolot opadł 2,7 m w pierwszych 3 s, raz dotknął
ziemi. Rzut 14 m/s z drążkiem do połowy do siebie (4°) od razu: opadł 1,6 m, potem wzniósł się ok. 15 m w 20 s. Zakręt RTL
na pełnym gazie wpadł w spiralę (przechylenie 74° mimo limitu 15°), bo szybszy silnik nie ma zapasu na różnicę ciągu;
z `THR_MAX` 85 sterowność wraca, ale wznoszenie spada do ok. 0,45 m/s przy 1,1 × przeciągnięcia. **Aero na A2212 albo się
wznosi, albo skręca.** Jeśli mimo to lecisz: tylko prosto, przed każdym zakrętem gaz do ok. 75 %, bez RTL.

1. Kopia obecnych parametrów z kalibracjami: `ensavid --link usb params save params/snapshots/aero-przed.param`.
2. Firmware: `firmware/build.sh board`, potem wgranie (FC po USB):
   `python .cache/ardupilot/Tools/scripts/uploader.py --port /dev/ttyACM0 .cache/firmware-out/arduplane.apj`.
   QGC tylko z *Advanced settings → Custom firmware file* (bez tego wgrywa oficjalny Plane albo Copter bez łatek).
   Płytka bez bootloadera: `arduplane_with_bl.hex` przez DFU (BOOT + USB).
3. Parametry od zera: `ensavid --link usb params set FORMAT_VERSION 0`, restart FC (kasuje WSZYSTKIE parametry, także
   kalibracje), potem push i restart 2–3 razy, aż nic nie brakuje:
   `ensavid --link usb --airframe aero params push --profile pilot --extra params/bench/plane-only.param --extra params/bench/plane-only-aero.param`
   (bez kontroli przed uzbrojeniem dodaj `--extra params/bench/no-prearm.param`).
4. Kalibracje w QGC: akcelerometr (6 pozycji) i poziom (aero leżące poziomo na brzuchu), radio **w trybie Mode 2**
   (ustaw przed startem kalibracji), kompas na zewnątrz z dala od metalu, pitot po 2–3 min nagrzewania (rurka osłonięta).
   Napięcie porównaj z miernikiem.
5. Sprawdzenia `ensavid --link usb ...`: `status`, `gnss` (fix, kompas wykryty), `orient` (`AHRS_ORIENTATION 0`),
   `modes` (góra MANUAL, środek FBWA, dół RTL), `servotest`, w MANUAL `--airframe aero servotrim 5 …` i `6 …`
   (środki 1550/1600), `motortest left 15` i `right 15` **bez śmigieł** (kierunki: `SERVO_BLH_RVMASK 3`), `groundtest`,
   `preflight --airframe aero`.
6. Przed lotem: środek ciężkości, śmigła przeciwbieżne, `motortest both 100 --time 3` przytrzymany (oba równo, bez
   „dławienia”), pakiet naładowany, uzbrojenie leżąc poziomo.
7. Lot: FBWA (środek), pełny gaz, rozbieg i mocny rzut pod wiatr, skrzydła poziomo, nos najwyżej 5° w górę. **Od razu
   drążek pitch do połowy do siebie** (4°), nie na środek: przy środku samolot opada. Zakręty tylko po zdjęciu gazu do
   ok. 75 %, bez RTL.

## 5. KALIBRACJA PO LOCIE

- `AIRSPEED_MIN` / `AIRSPEED_CRUISE` / `AIRSPEED_MAX`, `TRIM_THROTTLE`, `THR_MAX`
- trymy: `AHRS_TRIM_X`, `AHRS_TRIM_Y`, `SERVOn_TRIM`; `STAB_PITCH_DOWN`
- PID-y: baseline ma tylko wartości startowe przechyłu z symulacji (`RLL_RATE_*`, `docs/simulation.md`), domyślne są dla tego płatowca
  za słabe. **Obowiązkowo `AUTOTUNE`** w pierwszych lotach (tryb AUTOTUNE, pełne wychylenia drążka roll i pitch), potem ręcznie, jeśli trzeba,
  i zapis wyniku do `params/baseline.param` (`ensavid --link usb params diff` pokaże, co się zmieniło)
- prędkości (`AIRSPEED_*`, `TRIM_THROTTLE`) w baseline są z modelu przy założonej masie 1,45 kg i wymaganych silnikach: zważ samolot, wpisz masę do `sim/airframe.json`,
  uruchom `python -m ensavid.sim.aero` i popraw je przed pierwszym lotem, jeśli raport ostrzega 
- kalibracja pitota: `ARSPD_AUTOCAL` w locie kołowym, potem zapis `ARSPD_RATIO`
- filtry: do strojenia notchy włącz `INS_LOG_BAT_MASK` i zbadaj widmo wibracji w logu
