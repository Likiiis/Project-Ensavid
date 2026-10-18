# Gotowe binaria SITL

Statyczny ArduPlane 4.7.1 SITL (Linux x86_64) z łatkami z `firmware/patches/` gałęzi `main`.
Dla komputerów, na których kompilacja ArduPilota się nie udaje.

Nie pobieraj ręcznie: na gałęzi `main` uruchom `sim/get_sitl.sh`. Skrypt sprawdza sumę SHA-256 zapisaną
w `sim/prebuilt-sitl.sha256` na `main` i ostrzega, gdy łatki zmieniły się od zbudowania binarium.

Budowanie tego pliku: `firmware/build.sh sitl-release` (pliki w `.cache/firmware-out/`).
