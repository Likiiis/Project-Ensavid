# Uruchomienie i pierwszy lot

Wykonuj w kolejności. **Podczas wszystkich testów na ziemi zdejmij śmigło.**

## 1. Firmware

Pliki dla 4.7.1 (target `MatekF405-Wing`):

- pierwszy raz: `arduplane_with_bl.hex` – przez DFU (przytrzymaj BOOT, podłącz USB), np. STM32CubeProgrammer / dfu-util,
- kolejne aktualizacje: `arduplane.apj` – z Mission Plannera lub QGroundControl (Custom firmware).

`https://firmware.ardupilot.org/Plane/stable/MatekF405-Wing/` – sprawdź, że `git-version.txt` pokazuje przypiętą wersję
(`ardupilot.version`). Podbijając wersję: zmień pin, uruchom `tools/check_params.py`, popraw zgłoszone nazwy.

## 2. Parametry

1. Wczytaj `params/baseline.param`, potem `params/overlays/battery-<N>s.param`. Zapisz, zrestartuj FC.
2. Sprawdź w narzędziu, że `SERIAL6_PROTOCOL=23`, tryby lotu na CH5 działają zgodnie z komentarzem w pliku.
3. Ustaw `BATT_CAPACITY` (mAh) zgodnie z pakietem.

## 3. Kalibracje

- [ ] Akcelerometr (6 pozycji) i poziom (`AHRS_TRIM_X`, `AHRS_TRIM_Y`)
- [ ] Kompas (na zewnątrz, z silnikiem wyłączonym); sprawdź orientację modułu (`COMPASS_ORIENT`)
- [ ] Radio (min/max/trym `RCn_*`); sprawdź mapowanie kanałów (roll/pitch/gaz/yaw)
- [ ] Napięcie: porównaj z wielometrem, popraw `BATT_VOLT_MULT`
- [ ] Prąd: porównaj z wattometrem pod obciążeniem, popraw `BATT_AMP_PERVLT`

## 4. Testy na ziemi (bez śmigła)

- [ ] Kierunki serw w MANUAL i FBWA: lotki, ster wysokości, ster kierunku reagują zgodnie z drążkami
      **oraz** kompensują przechył/pochylenie samolotu w FBWA (pochyl płatowiec ręką). Odwróć `SERVOn_REVERSED` gdzie trzeba.
- [ ] Wychylenia i trymy: `SERVOn_MIN/MAX/TRIM`, ustaw mechanicznie neutrale
- [ ] Gaz: kalibracja ESC, silnik startuje dopiero po uzbrojeniu, brak ruchu przy rozbrojeniu
- [ ] Failsafe RC: wyłącz nadajnik → FC przechodzi w failsafe (`THR_FAILSAFE`, `FS_SHORT_ACTN`/`FS_LONG_ACTN`)
- [ ] Failsafe baterii: ustaw tymczasowo `BATT_LOW_VOLT` powyżej bieżącego napięcia i sprawdź reakcję
- [ ] Pre-arm: wszystkie testy przechodzą bez omijania (`ARMING_SKIPCHK=0`), GPS ma fix, home ustawiony
- [ ] Karta SD: logi się zapisują (`LOG_BACKEND_TYPE=1`)
- [ ] Środek ciężkości zgodny z planem producenta płatowca

## 5. Przed pierwszym lotem

- [ ] Ustaw `RTL_ALTITUDE` pod miejsce lotów (baseline: 60 m nad home) i ewentualnie fence
- [ ] Test zasięgu radia z pracującym silnikiem (zgodnie z procedurą nadajnika)
- [ ] Pierwszy lot: start w MANUAL, wytrymuj, przełącz na FBWA na bezpiecznej wysokości, RTL sprawdź w zasięgu wzroku

## 6. Po pierwszych lotach (dostrajanie, poza baseline'em)

Przejrzyj log (Mission Planner / MAVExplorer) i dopiero potem ustaw wartości zależne od płatowca:

- `AIRSPEED_MIN` / `AIRSPEED_CRUISE` / `AIRSPEED_MAX`, `TRIM_THROTTLE`, `THR_MAX`
- trymy: `AHRS_TRIM_X`, `AHRS_TRIM_Y`, `SERVOn_TRIM`; `STAB_PITCH_DOWN`
- PID-y: najpierw `AUTOTUNE` w FBWA (patrz dokumentacja ArduPlane), nie ręcznie
- pitot (MS4525/SDP3X na I2C1) – pierwszy zalecany dodatek; bez niego sterowanie prędkością w trybach
  automatycznych jest przybliżone
- filtry: do strojenia notch włącz `INS_LOG_BAT_MASK` i zbadaj widmo wibracji w logu
