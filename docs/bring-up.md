# Uruchomienie i pierwszy lot

Wykonuj w kolejności. **Podczas wszystkich testów na ziemi zdejmij śmigło.**

## 1. Firmware

Pliki dla 4.7.1 (target `MatekF405-Wing`):

- pierwszy raz: `arduplane_with_bl.hex` – przez DFU (przytrzymaj BOOT, podłącz USB), np. STM32CubeProgrammer / dfu-util,
- kolejne aktualizacje: `arduplane.apj` – z Mission Plannera lub QGroundControl (Custom firmware).

`https://firmware.ardupilot.org/Plane/stable/MatekF405-Wing/` – sprawdź, że `git-version.txt` pokazuje przypiętą wersję
(`ardupilot.version`). Podbijając wersję: zmień pin, uruchom `tools/check_params.py`, popraw zgłoszone nazwy.

## 2. Parametry

1. Wczytaj `params/baseline.param`. Zapisz, zrestartuj FC.
2. Sprawdź w narzędziu, że `SERIAL6_PROTOCOL=23`, tryby lotu na CH5 działają zgodnie z komentarzem w pliku.
3. Ustaw `BATT_CAPACITY` (mAh) zgodnie z pakietem.

## 3. Kalibracje

- [ ] Akcelerometr (6 pozycji) i poziom (`AHRS_TRIM_X`, `AHRS_TRIM_Y`)
- [ ] Radio (min/max/trym `RCn_*`); sprawdź mapowanie kanałów (roll/pitch/gaz/yaw)
- [ ] Napięcie: porównaj z wielometrem, popraw `BATT_VOLT_MULT`
- [ ] Prąd: porównaj z wattometrem pod obciążeniem, popraw `BATT_AMP_PERVLT` (domyślny 31.7 jest wg dokumentacji ArduPilota do zmiany)
- [ ] Kompas M10Q-5883: kalibracja, `COMPASS_ORIENT` zgodnie ze strzałką modułu, wiatr/silniki wyłączone

## 4. Testy na ziemi (bez śmigła)

- [ ] Nadajnik: drążek roll wysyłaj na **CH4** (miks w EdgeTX/OpenTX), pitch na CH2, gaz na CH3; sprawdź w narzędziu,
      że kanały zgadzają się z `RCMAP_*`. ELRS: ten sam bind phrase w nadajniku i RP1 V2, link działa, CRSF widoczny na `SERIAL6`
- [ ] Ogon: ustaw mechaniczne ograniczenia i `SERVO5/6_MIN/MAX/TRIM` **przed** podłączeniem cięgien do pełnego zakresu serw
      (serwa 180° nie mogą docierać do mechanicznych ograniczników ogona). Kierunki: drążek pitch w górę → właściwy ruch ogona;
      w FBWA pochylenie/przechylenie samolotu ręką → ogon przeciwdziała. Odwróć `SERVOn_REVERSED` gdzie trzeba
- [ ] Silniki (BEZ ŚMIGIEŁ): DShot300 działa, wszystkie 4 reagują na gaz dopiero po uzbrojeniu, brak ruchu po rozbrojeniu.
      Kierunek obrotu każdego silnika (w razie potrzeby zmień w ESC przez passthrough lub zamień dwie fazy), potem dobierz
      śmigła tak, żeby **przedni i tylny silnik każdej pary dawały ciąg do przodu**
- [ ] Różnicowy ciąg: w MANUAL wychyl ster kierunku w prawo → silniki prawe zwalniają, lewe przyspieszają (samolot ma skręcać w prawo).
      Jeśli odwrotnie, zamień funkcje 73/74 między parami albo ustaw ujemny kierunek steru
- [ ] Pitot: bez wiatru ciśnienie ≈ 0 m/s; dmuchnij w rurkę Pitota (wartość rośnie), zakryj otwór (nie zmienia się samoczynnie).
      Jeśli sensor się nie wykrywa, zmień `ARSPD_BUS`. Dopiero potem zostaw `ARSPD_USE=1`
- [ ] Failsafe RC: wyłącz nadajnik → FC przechodzi w failsafe (`THR_FAILSAFE`, `FS_SHORT_ACTN`/`FS_LONG_ACTN`)
- [ ] Failsafe baterii: ustaw tymczasowo `BATT_LOW_VOLT` powyżej bieżącego napięcia i sprawdź reakcję
- [ ] Pre-arm: wszystkie testy przechodzą bez omijania (`ARMING_SKIPCHK=0`), GPS ma fix, home ustawiony
- [ ] Karta SD: logi się zapisują (`LOG_BACKEND_TYPE=1`)
- [ ] Środek ciężkości zgodny z planem producenta płatowca

## 5. Przed pierwszym lotem

- [ ] Ustaw `RTL_ALTITUDE` pod miejsce lotów (baseline: 60 m nad home) i ewentualnie fence
- [ ] Test zasięgu radia z pracującym silnikiem (zgodnie z procedurą nadajnika)
- [ ] Pierwszy lot: start w MANUAL, wytrymuj, przełącz na FBWA na bezpiecznej wysokości, RTL sprawdź w zasięgu wzroku

## 6. Pierwszy lot: czego się spodziewać

Samolot nie ma lotek, a roll powstaje wtórnie ze sterowania yaw (patrz „Sterowanie bez lotek” w `docs/hardware.md`).
Zacznij od MANUAL na dużej wysokości, sprawdź, czy skręt ogonem i różnicą ciągu daje kontrolowany przechył. Jeśli samolot
tylko się ślizga, to płatowiec nie ma wystarczającego sprzężenia yaw–roll i ustawienia parametrów tego nie naprawią.
Wartości startowe `RUDD_DT_GAIN=20`, `YAW2SRV_DAMP=0.5`, `ROLL_LIMIT_DEG=30` to zgadnięte punkty wyjścia – dostrajaj z logów.

## 7. Po pierwszych lotach (dostrajanie, poza baseline'em)

Przejrzyj log (Mission Planner / MAVExplorer) i dopiero potem ustaw wartości zależne od płatowca:

- `AIRSPEED_MIN` / `AIRSPEED_CRUISE` / `AIRSPEED_MAX`, `TRIM_THROTTLE`, `THR_MAX`
- trymy: `AHRS_TRIM_X`, `AHRS_TRIM_Y`, `SERVOn_TRIM`; `STAB_PITCH_DOWN`
- PID-y: najpierw `AUTOTUNE` w FBWA (patrz dokumentacja ArduPlane), nie ręcznie
- kalibracja pitota: `ARSPD_AUTOCAL` w locie kołowym, potem zapis `ARSPD_RATIO`
- filtry: do strojenia notch włącz `INS_LOG_BAT_MASK` i zbadaj widmo wibracji w logu
