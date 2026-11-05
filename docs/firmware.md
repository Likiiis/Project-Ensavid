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
nakłada łatki po kolei i buduje. Toolchain ARM (gcc 10-2020-q4, ten sam co w instrukcji ArduPilota) pobiera się sam do `.cache/toolchain`.

Zweryfikowane: build 4.7.1 + łatki na MatekF405-Wing zajmuje 933 008 B flasha, **wolne 50 020 B** (stan z 2026-10-18).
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

`ROLL_DT_GAIN` pozwala stroić udział silników w skręcie osobno od ogona. Różnica ciągu daje moment yaw, a na tym płatowcu
(skrzydło bez wzniosu, silniki tuż przed skrzydłem) także przechył: przez strumień śmigła na skrzydle i moment reakcyjny śmigieł.
W SITL na modelu z CAD poprawia śledzenie przechyłu z 6,1° do 5,3° RMS przy dostrojonych wzmocnieniach, czyli niewiele:
do pierwszych lotów wystarcza oficjalne 4.7.1 (`docs/simulation.md`).
Działa tylko na własnym firmware. Parametru nie ma w plikach `params/`, bo `tools/check_params.py` sprawdza je względem
oficjalnej wersji 4.7.1; ustaw go ręcznie po wgraniu własnego firmware (zacznij od 0, zwiększaj w locie FBWA).
Sprawdzony testem `pytest -m sitl -k roll_dt`.

## Zasady dodawania łatek

- Jedna zmiana = jeden plik `NNNN-opis.patch` z opisem w nagłówku (`git apply` ignoruje tekst przed `diff --git`).
- Zmiana powstaje w `.cache/ardupilot`, potem `git diff > firmware/patches/NNNN-....patch`; `firmware/build.sh` i tak cofa drzewo przed budową.
- Nowe parametry: domyślnie wartość, która nie zmienia zachowania; wolny indeks w grupie parametrów sprawdź w źródłach tej wersji.
- Każda łatka zmieniająca działanie firmware ma test w SITL (łatki samego systemu budowania sprawdza udany build).
- Przy zmianie wersji ArduPilota: podbij `ardupilot.version`, usuń `.cache/ardupilot`, zbuduj; łatki, które się nie nakładają, popraw.
