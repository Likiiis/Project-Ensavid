# Project Ensavid

Baseline konfiguracji ArduPilot (ArduPlane) dla samolotu RC na kontrolerze **Matek F405-Wing V2**:

Pełna lista połączeń sprzętowych (przewód po przewodzie): [`docs/wiring.md`](docs/wiring.md).

| Część | Gdzie | Opis |
|---|---|---|
| Konfiguracja | `params/` | baseline + profile sterowania (pilot / laptop) |
| Symulacja | `sim/`, `ensavid/sim/` | ArduPlane SITL + model fizyki tego płatowca: [`docs/simulation.md`](docs/simulation.md) |
| Oprogramowanie naziemne | `ensavid/gcs/` | `ensavid preflight / params / status`, propozycje stacji naziemnej: [`docs/ground-software.md`](docs/ground-software.md) |
| Własny firmware | `firmware/` | ArduPlane 4.7.1 + łatki, build na płytkę i SITL: [`docs/firmware.md`](docs/firmware.md) |

## Szybki start (Linux)

```
python3 -m venv .venv && . .venv/bin/activate
pip install -e '.[dev]'
sim/get_sitl.sh                  # gotowy SITL bez kompilacji (albo: firmware/build.sh sitl, patrz docs/simulation.md)
tools/doctor.sh                  # gdy coś nie działa: co brakuje i jak naprawić
tools/check.sh --sitl            # wszystkie sprawdzenia: parametry, testy, loty w symulacji (przed każdym pushem)
sim/run_sitl.sh pilot            # symulacja do ręcznej zabawy
python -m ensavid.sim.joystick   # (drugi terminal) latanie w symulacji Pocketem podłączonym przez USB jako joystick
python -m ensavid.sim.aero       # charakterystyki aerodynamiczne modelu: przeciągnięcie, doskonałość, prędkości, gaz
```

## Set-up

1. Wgraj firmware (patrz `docs/bring-up.md`, krok 1).
2. W Mission Plannerze / MAVProxy wczytaj `params/baseline.param`, a potem **jeden** profil z `params/profiles/`:
   `pilot-crsf.param` (sterowanie z pilota) albo `laptop-mavlink.param` (sterowanie z laptopa). Opis: [`docs/control-modes.md`](docs/control-modes.md).
3. Zrestartuj FC i przejdź checklistę z `docs/bring-up.md`.

## Walidacja parametrów
Przetestowany i zdevelopowany z mojej strony skrypcik do testowania czy nie jest nadpisywany baseline, czy nie sa wykorzystywane funkcje wyciete z buildu dla tego FC (ogarniczenie pamieciowe). Do uruchomienia po kazdej zmianie softu ardu-pilota na nowsza, bo moga sie zmienic nazwy parametrow
```
python3 tools/check_params.py
```

## Założenia baseline'u (WSTEPNE)

- Sterowanie: ogon obracany dwoma serwami (pitch → `Elevator`, yaw → `Rudder`), Roll przez ster kierunku (`RUDDER_ONLY`) wspierany różnicą ciągu lewy/prawy. Drążek roll musi iść na CH4 w nadajniku.
- Napęd: 2 silniki A2212 1400KV, po jednym z każdej strony, ciągnące (wały skierowane do przodu). Regulatory Jupiter 35A z AM32 na DShot300 (wyjście 1 lewy, 2 prawy), zasilane z padów FC.
- Serwa ogona na 5 V (domyślne `Vx`).
- Aparatura RadioMaster Pocket (ELRS) + odbiornik RP1 V2 na UART1. Dwa tryby: z pilota (CRSF) i z laptopa (MAVLink przez ELRS i WiFi Pocket).
- GPS Matek M10Q-5883 na UART3 i I2C2 (`DA2/CL2`); pitot Matek ASPD-4525 na I2C1 (`DA1/CL1`, `ARSPD_BUS=0`).
- CH5: przełącznik uzbrajania (ELRS przesyła CH5 jako 2-pozycyjny). CH6: przełącznik trybów 3-pozycyjny MANUAL / FBWA / RTL.
- Pakiet LiPo 3S.

Wartości zależne od konkretnego płatowca (prędkości, trymy, PID-y, kierunki serw, pojemność pakietu)
celowo **nie** wchodzą do baseline'u i beda project specific.
