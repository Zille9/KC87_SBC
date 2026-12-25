# ESP32-KC-87 Emulator – Kurzreferenz & Dokumentation

Diese Kurzreferenz fasst die Steuerungstasten, Grafikmodi, Speicheraufteilung und HC-BASIC-Grafikbefehle des **ESP32-KC-87 Emulators** (inklusive Robotron-Grafikmodul `GRAF` und KRT-Vollgrafikkarte `GRAFP`) zusammen.

![Screenshot](Screenshots/MEGAROM.jpg?raw=true)

---

## 1. Steuerungstasten (`F6–F12`)

| Taste | Funktion | Beschreibung |
| :--- | :--- | :--- |
| **`F6`** | **16-Farben-Umbau / Blinken** | Wechselt zwischen den originalen 8 Vordergrundfarben mit Blink-Bit (`Bit 7`) und dem 16-Farben-Umbau ohne Blinken. |
| **`F7`** | **CPU-Takt (Turbo)** | Schaltet zwischen Originaltakt (~2,45 MHz) und Turbomodus (~5,8 MHz) um. |
| **`F8`** | **Grafikmodus wählen** | Wechselt zwischen:<br>• **Modus 0**: Standard-Textmodus (`40 × 24` Zeichen)<br>• **Modus 1**: Robotron-Grafikmodul (`256 × 192` Pixel, Flash-ROM `GRAF`)<br>•**Modus 2**: KRT-Vollgrafikkarte (`320 × 192` Pixel, `GRAFP` im RAM) |
| **`F4`** | **Megarom     wählen** | aktiviert den 3,5MB Megarom |
| **`F9`** | **Hexmonitor** | Öffnet die Speicheransicht zur direkten Kontrolle von RAM, ROM und Video-RAM. |
| **`Shift + F10`** | **Kaltstart / Reset** | Setzt den KC 87 komplett zurück. |
| **`F12`** | **SD-Karten-Menü** | Lädt `.TAP`-, `.KCC`- oder `.COM`-Dateien direkt von der SD-Karte. |

---

## 2. Grafikmodi & Initialisierung (`HC-BASIC`)

### Modus 1: Robotron-Grafikmodul (`256 × 192` Pixel)
1. Mit **`F8`** auf **Modus 1** schalten (`graf_rom_bin` ab `0x8E60`).
2. Im `OS >` den Befehl **`GRAF`** eingeben.
3. **`BASIC`** starten und bei `MEMORY END?` den Wert **`35840`** (`0x8C00`) eingeben.

### Modus 2: KRT-Vollgrafikkarte / Pohlers-Grafik (`320 × 192` Pixel)
1. Mit **`F8`** auf **Modus 2** schalten (`grafp_rom_bin` wird ins beschreibbare RAM `0x8D60..0xA7FF` kopiert).
2. **`BASIC`** starten und bei `MEMORY END?` den Wert **`35840`** (`0x8C00`) eingeben.
3. Im Programm oder Direktmodus **`CALL -29344`** (`0x8D60`) ausführen, um `GRAFP` zu initialisieren.

#### Beispielprogramm für `320 × 192` KRT-Vollgrafik
```basic
10 REM GRAFIKMODUL MIT F3 AKTIVIEREN
20 SCREEN 1:GCLS
30 LINE(0,0)-(319,191)
40 CIRCLE(160,96),85
50 GOTO 50
```
![Screenshot](Screenshots/GRAPH2.jpg?raw=true)
---

## 3. HC-BASIC-Grafikbefehle (`GRAF` & `GRAFP`)

| Befehl | Beschreibung |
| :--- | :--- |
| **`SCREEN 1` / `SCREEN 0`** | Schaltet zwischen Grafikbildschirm (`320 × 192` bzw. `256 × 192`) und Textmodus um. |
| **`GCLS`** | Löscht den kompletten Grafikspeicher. |
| **`PSET (x, y)`** | Setzt einen einzelnen Bildpunkt an den Koordinaten `(x, y)`. |
| **`PRESET (x, y)`** | Löscht einen einzelnen Bildpunkt an den Koordinaten `(x, y)`. |
| **`LINE (x1, y1) - (x2, y2)`** | Zeichnet eine Linie zwischen `(x1, y1)` und `(x2, y2)` (optional mit `, B` für Rechteck oder `, BF` für gefülltes Rechteck). |
| **`CIRCLE (x, y), r`** | Zeichnet einen Kreis mit Mittelpunkt `(x, y)` und Radius `r`. |
| **`PAINT (x, y)`** | Füllt eine geschlossene Fläche ab dem Startpunkt `(x, y)`. |
| **`LABEL "Text"`** | Gibt Text direkt an der aktuellen Grafikposition aus. |
| **`ZERO x, y`** | Setzt den Koordinatenursprung auf `(x, y)`. |
| **`SCALE sx, sy`** | Setzt die Skalierungsfaktoren für X- und Y-Achse. |

![Screenshot](Screenshots/EXPLORER.jpg?raw=true)
---
## 4. Technische Architektur (Kurzübersicht)

* **Robotron-Grafikzusatz (`Modus 1`)**: `6 KB` Grafik-RAM (`gfx_vram[0x1800]`), gesteuert über I/O-Ports `0xB8..0xBB`, schreibgeschütztes Treiber-ROM ab `0x8E60`.
* **KRT-Vollgrafikkarte (`Modus 2`)**: `8 KB` Grafik-RAM (`krt_vram[0x2000]`) in 8 verschachtelten Scanline-Bänken (`BWS-G 1..8`, `Bit 0..2` von `Port 0xB8`), eingeblendet im Adressbereich `0xEC00..0xEFBF` (Systembereich `0xEFC0..0xEFFF` bleibt im Haupt-VRAM geschützt). Farbattributierung erfolgt direkt über den KC-87-Farbspeicher `0xE800..0xEBBF`.
* **Treiber `GRAFP`**: Liegt im beschreibbaren RAM `0x8D60..0xA7FF`, damit interne Arbeitsvariablen (`g_bitmask_y`, `g_memptr`, `atrib`) während der Laufzeit aktualisiert werden können.

![Screenshot](Screenshots/SPIEL.jpg?raw=true)
