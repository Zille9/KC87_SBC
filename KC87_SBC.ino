/////////////////////////////////////////////////////////////////////////////////////
//                                                                                 //
//              Emulator des DDR-Kleincomputers KC87.2  V1.2                       //
//              Videoausgabe 320x200 über FabGl mit 8 Vor-und Hintergrundfarben    //
//              100% - Originalgeschwindigkeit, Soundausgabe GPIO25                //
//              für TTGO VGA32, Olimex-SBC                                         //
//              48kB Ram (Vollausbau mit 2 Ram-Moduen)                             //
//              ROM-Basic, SD-Kartenanbindung (F11-save F12-load)                  //
//              Speichermonitor (F9)                                               //
//              Speichermonitor (F10-Warmstart Shift+F10-Hardreset                 //
//              Funktionstasten F1-List, F2-Run, F8-Grafiksymbole                  //
//              Laden von Tap - Dateien                                            //
//              Textmode - Robotron Grafikzusatz - Krt-Grafik über F3 umschaltbar  //
//              Turbomodus An/Aus F5 (Normal/2fach)                                //
//              programmiert von @Zille9 11/2026                                   //
//                                                                                 //
//                                                                                 //
/////////////////////////////////////////////////////////////////////////////////////

#include "fabgl.h"
#include "emudevs/Z80.h"
#include "chips_common.h"
#include "z80.h"
#include "z80pio.h"
#include "z80ctc.h"
#include "kbd.h"
#include "z9001-roms.h"
#include "graf_bin.h"  //Grafiktreiber graf_com.tap für Robotron Grafikzusatz
#include "grafp_bin.h" //Grafiktreiber grafp.tap für Krt-Grafik
#include "VDIP_KC87.h" //USB-Funktion 
KC87usb vdip;
#include "esp_ota_ops.h"
#include "esp_partition.h"

#include <SPI.h>
#include <SD.h>
#include <vector>

#define SD_CS_PIN   13
#define SD_MOSI_PIN 12
#define SD_MISO_PIN 35  //2 für TTGO-VGA
#define SD_SCK_PIN  14

static SPIClass sdSPI(HSPI);
static bool sd_ready = false;

#define KC87_MEM_SIZE  0xC000 //49152
#define KC87_FONT_SIZE 0x0800 //2048
#define KC87_COLS      16
#define KC87_KEYBU_ADDR 0x0025
static bool kc_graphic_mode = false;
static bool kc_capslock_mode = false;

fabgl::VGA16Controller DisplayController;
fabgl::PS2Controller   PS2Controller;
fabgl::Keyboard Keyboard;
fabgl::Z80             cpu;

uint8_t mem[KC87_MEM_SIZE];                  // 48 KB RAM (0x0000..0xBFFF)
uint8_t vram[KC87_FONT_SIZE];                 // 2 KB Farb- & Bildwiederholspeicher (0xE800..0xEFFF)

// --- ROBOTRON GRAFIKZUSATZ (256 x 192 PIXEL, 6 KB EXTERNES RAM) ---
uint8_t gfx_vram[0x2000];    // 6 KB Grafikspeicher (192 Zeilen x 32 Bytes)
uint8_t gfx_port_ctrl = 0x00;   // INK (0..2), PAPER (3..5), Bit 6 = Grafik sichtbar, Bit 7 = Grafik aktiv
uint8_t gfx_addr_low = 0x00; // Low-Byte der externen RAM-Adresse (Port 0x89)
uint8_t gfx_addr_high = 0x00;

// --- KRT-VOLLGRAFIKKARTE (320 x 192 PIXEL, 8 BÄNKE À 1 KB FÜR CRT80) ---
uint8_t krt_vram[0x2000];
uint8_t krt_port_b8 = 0x00;

// Mega-ROM-Modul (256 x 10 KB = 2,5 MB auf SD-Karte "/megarom.bin"):
bool megarom_enabled = false;
bool megarom_hw_off = false; // Wird durch OUT (0x06), 0x00 gesetzt (blendet internes BASIC ein!)
uint8_t megarom_bank = 0;
uint8_t megarom_rom_off = 0; // Bit 7 bei Varianten mit ROM-Abschaltung
uint8_t* megarom_psram = nullptr;
//uint8_t megarom_buf[10240];    //SD-Card-Variante des Megamoduls
size_t megarom_size = 0;
File megarom_file;
volatile uint8_t kc87_joy_e = 0;


const uint8_t *fast_font = dump_kc87_font_2_bin; // Direkt im Flash (spart 2 KB RAM!)

// Echte Z80-Peripherie-Chips & Tastaturmatrix aus floooh/chips
static z80pio_t pio1;
static z80pio_t pio2;
static z80ctc_t ctc;
static kbd_t    kbd;
uint32_t last_ctc0_ms = 0;

#define KC87_CURS_FLAG 0x0027 // Dezimal 39: 0 = Cursor aus (POKE 39,0), != 0 = an
#define KC87_CURS_CHAR 0x0029 // Dezimal 41: Cursor-Zeichen (Standard: 0x7F oder '_')
#define KC87_CURS_COL  0x002B // Dezimal 43: Spalte (1..40)
#define KC87_CURS_ROW  0x002C // Dezimal 44: Zeile (1..24)

// FabGL VGA16 Farbzuordnung
// 0=Schwarz, 1=Rot, 2=Grün, 3=Gelb, 4=Blau, 5=Magenta, 6=Cyan, 7=Hellgrau/Weiß,
// 8=Dunkelgrau, 9=Hellrot, 10=Hellgrün, 11=Hellgelb, 12=Hellblau, 13=Hellmagenta, 14=Hellcyan, 15=Weiß
const uint8_t kc87_to_vga16[KC87_COLS] = {
  // Farben 0..7 (Standard-KC-87):
  0,  // 0: Schwarz
  1,  // 1: Rot
  2,  // 2: Grün
  3,  // 3: Gelb
  4,  // 4: Blau
  5,  // 5: Magenta
  6,  // 6: Cyan
  15, // 7: Weiß

  // Farben 8..15 (16-Farb-Umbau über Bit 7 = +128 im Farbattribut):
  11, // 8:  Beige / Hellgelb
  9,  // 9:  Karmin / Hellrot
  10, // 10: Lind / Hellgrün
  3,  // 11: Orange / Gelb-Rot
  12, // 12: Himmel / Hellblau
  13, // 13: Veilchen / Hellmagenta
  14, // 14: Wasser / Hellcyan
  7   // 15: Grau (Hellgrau)
};

bool color16_mode = false; // true = 16-Farben-Umbau aktiv, false = Original 8 Farben + Blink-Bit

#define KC87_AUDIO_PIN 25

static bool    ctc0_wait_tc   = false;
static bool    ctc0_running   = false;
static uint8_t ctc0_tc        = 0;
static int     ctc0_prescaler = 16;
static bool    sound_active   = false;
static bool    os_beep_running = false;
//bool gfx_module_enabled = false;   // true = Grafikmodul eingesteckt, false = deaktiviert (reiner KC 87)
uint8_t gfx_mode = 2;                // Grafikmodi 0=Textmodus 1=Robotron-Grafik 2=KRT-Grafik
bool turbo_mode = false;             // false = Original 2,46 MHz, true = Turbomodus (~6x schneller)
bool help_menu_active = false;       // kleines Hilfe-Menu

uint32_t osd_until_ms = 0;
const char* osd_text = "";

String saveKC87Screenshot() {
  if (!sd_ready) sd_ready = SD.begin(SD_CS_PIN, sdSPI);
  if (!sd_ready) return " KEINE SD-KARTE! ";
  if (!SD.exists("/KC87")) SD.mkdir("/KC87");

  // Freien Dateinamen /KC87/SNAP000.BMP .. SNAP999.BMP suchen
  char path[32];
  bool found = false;
  for (int n = 0; n < 1000; n++) {
    snprintf(path, sizeof(path), "/KC87/SNAP%03d.BMP", n);
    if (!SD.exists(path)) {
      found = true;
      break;
    }
  }
  if (!found) return " SNAP-LIMIT (999) ";

  File f = SD.open(path, FILE_WRITE);
  if (!f) return " BMP FEHLER! ";

  // 4-Bit BMP Header (320 x 200, 16 Farben = 54 + 64 + 32000 = 32.118 Bytes)
  const uint32_t hdr_size  = 14 + 40 + 64;
  const uint32_t img_size  = 160UL * 200UL; // 320 Pixel / 2 = 160 Bytes pro Zeile
  const uint32_t file_size = hdr_size + img_size;

  uint8_t bmp_hdr[54] = { 0 };
  bmp_hdr[0]  = 'B';
  bmp_hdr[1]  = 'M';
  bmp_hdr[2]  = file_size & 0xFF;
  bmp_hdr[3]  = (file_size >> 8) & 0xFF;
  bmp_hdr[4]  = (file_size >> 16) & 0xFF;
  bmp_hdr[5]  = (file_size >> 24) & 0xFF;
  bmp_hdr[10] = hdr_size & 0xFF;
  bmp_hdr[14] = 40;               // BITMAPINFOHEADER Größe
  bmp_hdr[18] = 320 & 0xFF;       // Breite = 320
  bmp_hdr[19] = (320 >> 8) & 0xFF;
  bmp_hdr[22] = 200 & 0xFF;       // Höhe = 200 (positiv = Bottom-Up BMP)
  bmp_hdr[23] = (200 >> 8) & 0xFF;
  bmp_hdr[26] = 1;                // Planes = 1
  bmp_hdr[28] = 4;                // 4 Bit pro Pixel (16 Farben)
  bmp_hdr[34] = img_size & 0xFF;
  bmp_hdr[35] = (img_size >> 8) & 0xFF;
  f.write(bmp_hdr, 54);

  // Standard-VGA16-Palette (BGR0) exakt passend zu kc87_to_vga16
  const uint8_t vga16_bgr[16][3] = {
    {   0,   0,   0 }, // 0: Schwarz
    {   0,   0, 170 }, // 1: Rot
    {   0, 170,   0 }, // 2: Grün
    {   0, 170, 170 }, // 3: Gelb / Braun
    { 170,   0,   0 }, // 4: Blau
    { 170,   0, 170 }, // 5: Magenta
    { 170, 170,   0 }, // 6: Cyan
    { 170, 170, 170 }, // 7: Hellgrau
    {  85,  85,  85 }, // 8: Dunkelgrau
    {  85,  85, 255 }, // 9: Hellrot
    {  85, 255,  85 }, // 10: Hellgrün
    {  85, 255, 255 }, // 11: Hellgelb
    { 255,  85,  85 }, // 12: Hellblau
    { 255,  85, 255 }, // 13: Hellmagenta
    { 255, 255,  85 }, // 14: Hellcyan
    { 255, 255, 255 }  // 15: Weiß
  };
  for (int i = 0; i < 16; i++) {
    uint8_t pal[4] = { vga16_bgr[i][0], vga16_bgr[i][1], vga16_bgr[i][2], 0x00 };
    f.write(pal, 4);
  }

  // Alle 200 Zeilen (von unten y=199 nach oben y=0) aus dem VGA16-Scanline-Puffer schreiben
  for (int y = 199; y >= 0; y--) {
    uint8_t* line = DisplayController.getScanline(y);
    f.write(line, 160);
  }

  f.close();
  static char msg[24];
  snprintf(msg, sizeof(msg), " %s ", path + 6); // z. B. " SNAP000.BMP "
  return String(msg);
}


void updateKC87Sound() {
  static uint32_t prev_freq = 0xFFFFFFFF; // Erzwingt beim allerersten Aufruf ein sauberes Initialisieren
  uint32_t target_freq = 0;
  if (sound_active && ctc0_tc > 0 && ctc0_prescaler > 0) {
    uint32_t freq = 2457600UL / (2UL * ctc0_prescaler * ctc0_tc);
    if (freq >= 40 && freq <= 12000) {
      target_freq = freq;
    }
  }
  // Hardware-Timer NUR anfassen, wenn sich die Frequenz wirklich geändert hat!
  if (target_freq == prev_freq) return;
  prev_freq = target_freq;
  ledcWriteTone(0, target_freq);
}

int readByte(void *context, int address) {
  uint16_t addr = address & 0xFFFF;

  // Modus 1 (F8): Robotron-Grafikmodul (256 x 192) ab 0x8E60 aus Flash einblenden
  if (gfx_mode == 1 && addr >= 0x8E60 && addr < (0x8E60 + sizeof(graf_rom_bin))) {
    return pgm_read_byte(&graf_rom_bin[addr - 0x8E60]);
  }

  if (addr < 0xC000) return mem[addr];
  // Mega-ROM-Modul (KCemu-Format: 5 x 256 x 2 KB = 2560 KB für 0xC000..0xE7FF):
  if (megarom_enabled && megarom_psram != nullptr && addr >= 0xC000 && addr < 0xE800) {
    uint16_t rel = addr - 0xC000;            // 0 .. 0x27FF (0 .. 10239)
    uint32_t slice = rel >> 11;              // 0..4 (welches der fünf 2-KB-EPROM-Fenster)
    uint32_t offset = (slice * 524288UL) + ((uint32_t)megarom_bank * 2048UL) + (rel & 0x07FF);
    return (offset < megarom_size) ? megarom_psram[offset] : 0xFF;
  }

  if (addr < 0xE000) return dump_z9001_basic_bin[addr - 0xC000];
  if (addr < 0xE800) return dump_kc87_os_2_bin[addr - 0xE000];

  // Farbspeicher & KRT-Grafikbänke (0xE800..0xEFFF)
  if (addr < 0xF000) {
    bool krt_active = (gfx_mode == 2) && ((krt_port_b8 & 0x18) != 0);
    if (krt_active && addr >= 0xEC00 && addr < 0xEFC0) {
      uint8_t krt_bank = krt_port_b8 & 0x07;
      return krt_vram[(krt_bank << 10) + (addr - 0xEC00)];
    }
    return vram[addr - 0xE800];
  }
  
// JOYST-Systemaufruf (0xFE8F..0xFE95) für Mega-ROM-MENU bedienen:
  if (addr >= 0xFE8F && addr <= 0xFE95) {
    if (addr == 0xFE8F) return 0x1E;                               // LD E, n
    if (addr == 0xFE90) return kc87_joy_e;                         // E = Richtung / Klick
    if (addr == 0xFE91) return 0x16;                               // LD D, n
    if (addr == 0xFE92) return (kc87_joy_e != 0) ? 0x40 : 0x00;    // D = 0x40 nur bei Tastendruck!
    if (addr == 0xFE93) return 0x2E;                               // LD L, n
    if (addr == 0xFE94) return 0x80;                               // L = 0x80
    return 0xC9;                                                   // RET
  }
  
  return dump_kc87_os_2_bin[0x1000 + (addr - 0xF000)];
}

void writeByte(void *context, int address, int value) {
  uint16_t addr = address & 0xFFFF;

  // Nur Modus 1 (Robotron-ROM) schreibschützen; Modus 2 (GRAFP) braucht beschreibbares RAM!
  if (gfx_mode == 1 && addr >= 0x8E60 && addr < 0xA800) {
    return;
  }

  if (addr < 0xC000) {
    if (addr == 0x006A) {
      if (value > 0) {
        static uint8_t beep_skip = 0;
        value = ((++beep_skip & 0x1F) == 0) ? 1 : 0;
      }
    }
    mem[addr] = (uint8_t)value;
  } else if (addr >= 0xE800 && addr < 0xEC00) {
    vram[addr - 0xE800] = (uint8_t)value; // Farbspeicher (0xE800..0xEBFF)
  } else if (addr >= 0xEC00 && addr < 0xF000) {
    bool krt_active = (gfx_mode == 2) && ((krt_port_b8 & 0x18) != 0);
    if (krt_active && addr < 0xEFC0) {
      uint8_t krt_bank = krt_port_b8 & 0x07;
      krt_vram[(krt_bank << 10) + (addr - 0xEC00)] = (uint8_t)value;
    } else {
      vram[addr - 0xE800] = (uint8_t)value;
    }
  }
}



int readWord(void *context, int address) {
  uint16_t addr = address & 0xFFFF;
  return mem[addr] | (mem[(uint16_t)(addr + 1)] << 8);
}

void writeWord(void *context, int address, int value) {
  writeByte(context, address, value & 0xFF);
  writeByte(context, address + 1, (value >> 8) & 0xFF);
}

// --- 2. Z80-PIO & CTC Peripherie-Anbindung ---
uint64_t tickPeripherals(uint64_t pins) {
  // Interrupt-Daisy-Chain freigeben (sonst darf PIO2 keinen INT auslösen!)
  pins |= Z80PIO_IEIO | Z80CTC_IEIO;

  // CTC: 0x80..0x83 | PIO1: 0x88..0x8B | PIO2: 0x90..0x93
  if (pins & Z80_IORQ) {
    uint8_t port = pins & 0xFF;
    if ((port & 0xF8) == 0x80) pins |= Z80CTC_CE;
    if ((port & 0xF8) == 0x88) pins |= Z80PIO_CE;
  }

  // Z80-CTC Kanal 2 & 3 Trigger-Eingänge (CLKTRG2 / CLKTRG3) mit 50-Hz-Quarztakt versorgen:
  static uint32_t last_50hz_us = 0;
  static bool clk50_state = false;
  uint32_t now_us = micros();
  if ((uint32_t)(now_us - last_50hz_us) >= 10000) { // alle 10 ms umschalten = 50 Hz
    last_50hz_us = now_us;
    clk50_state = !clk50_state;
  }
  if (clk50_state) pins |= (Z80CTC_CLKTRG2 | Z80CTC_CLKTRG3);
  else             pins &= ~(Z80CTC_CLKTRG2 | Z80CTC_CLKTRG3);

  pins = z80ctc_tick(&ctc, pins);

  // PIO 1 (0x88..0x8B)
  uint64_t pio1_pins = pins;
  if ((pins & Z80_IORQ) && ((pins & 0xFC) == 0x88)) pio1_pins |= Z80PIO_CE;
  else pio1_pins &= ~Z80PIO_CE;
  Z80PIO_SET_PA(pio1_pins, (uint8_t)(~kc87_joy_e) | 0x80);
  Z80PIO_SET_PB(pio1_pins, 0xFF);
  pio1_pins = z80pio_tick(&pio1, pio1_pins);
  /*
    uint64_t pio1_pins = pins;
    if ((pins & Z80_IORQ) && ((pins & 0xFC) == 0x88)) pio1_pins |= Z80PIO_CE;
    else pio1_pins &= ~Z80PIO_CE;
    Z80PIO_SET_PA(pio1_pins, 0xFF);
    Z80PIO_SET_PB(pio1_pins, 0xFF);
    pio1_pins = z80pio_tick(&pio1, pio1_pins);
  */
  // PIO 2 (0x90..0x93) + bidirektionale Tastaturmatrix (PA <-> PB)
  uint64_t pio2_pins = pins;
  if ((pins & Z80_IORQ) && ((pins & 0xFC) == 0x90)) {
    pio2_pins |= Z80PIO_CE;

    // 1. Standardrichtung (OS/BASIC): Port A Spalten -> Port B Zeilen
    uint8_t col_mask = ~pio2.port[Z80PIO_PORT_A].output;
    kbd_set_active_columns(&kbd, col_mask);
    uint8_t row_data = ~kbd_scan_lines(&kbd);

    // 2. Umgekehrte Richtung : Port B  Zeilen -> Port A Spalten
    uint8_t line_mask = ~pio2.port[Z80PIO_PORT_B].output;
    kbd_set_active_lines(&kbd, line_mask);
    uint8_t col_data = ~kbd_scan_columns(&kbd);

    Z80PIO_SET_PA(pio2_pins, col_data);
    Z80PIO_SET_PB(pio2_pins, row_data);
  } else {
    pio2_pins &= ~Z80PIO_CE;
  }
  pio2_pins = z80pio_tick(&pio2, pio2_pins);

  // Datenbus & INT-Leitung zurückführen (inkl. CTC 0x80..0x83!)
  if ((pins & Z80_IORQ) && (pins & Z80_RD)) {
    if ((pins & 0xFC) == 0x80) Z80_SET_DATA(pins, Z80_GET_DATA(pins)); // CTC-Datenbus ist bereits in pins
    if ((pins & 0xFC) == 0x88) Z80_SET_DATA(pins, Z80_GET_DATA(pio1_pins));
    if ((pins & 0xFC) == 0x90) Z80_SET_DATA(pins, Z80_GET_DATA(pio2_pins));
  }
  if ((pins & Z80_INT) || (pio1_pins & Z80_INT) || (pio2_pins & Z80_INT)) {
    pins |= Z80_INT;
  }

  // Interrupt an fabgl::Z80 weiterreichen, sobald IFF1 aktiv ist
  if ((pins & Z80_INT) && cpu.getIFF1()) {
    // IEIO muss auch beim Interrupt-Acknowledge (M1 + IORQ) gesetzt sein, sonst liefert der CTC keinen Vektor!
    uint64_t iack = Z80_M1 | Z80_IORQ | Z80CTC_IEIO | Z80PIO_IEIO;
    iack = z80ctc_tick(&ctc, iack);
    iack = z80pio_tick(&pio1, iack);
    iack = z80pio_tick(&pio2, iack);
    uint8_t vec = Z80_GET_DATA(iack);
    cpu.IRQ(vec);
  }

  return pins;
}

int readIO(void *context, int address) {
  uint8_t port = address & 0xFF;

  if (((port & 0xFC) == 0xDC || (port & 0xFC) == 0xAC) && vdip.enabled) { //if ((port & 0xFC) == 0xDC && vdip.enabled) {
    return vdip.readIO(port);
  }

  if (gfx_mode == 1 && port == 0xBA && (gfx_port_ctrl & 0x08)) {
    uint16_t ext_addr = mem[0x7FEE] | (mem[0x7FEF] << 8);
    return (ext_addr < 0x1800) ? gfx_vram[ext_addr] : 0x00;
  }
  if (gfx_mode == 2 && port == 0xB8) {
    return krt_port_b8;
  }
  uint64_t pins = Z80_IORQ | Z80_RD | (address & 0xFFFF);
  pins = tickPeripherals(pins);
  return Z80_GET_DATA(pins);
}

void writeIO(void *context, int address, int value) {
  uint8_t port = address & 0xFF;
  uint8_t val  = value & 0xFF;

  if (((port & 0xFC) == 0xDC || (port & 0xFC) == 0xAC) && vdip.enabled) { //if ((port & 0xFC) == 0xDC && vdip.enabled) {
    vdip.writeIO(port, val);
    return;
  }

  if (port == 0xFF && megarom_enabled && megarom_psram != nullptr) {
    megarom_bank = val;
    return;
  }


  if (gfx_mode == 1) {
    // Modus 1: Robotron-Grafikzusatz (256 x 192 über Ports 0xB8..0xBA -> gfx_vram)
    if (port == 0xB8) {
      gfx_port_ctrl = val;
      return;
    }
    if (port == 0xB9) {
      gfx_addr_low  = val;
      return;
    }
    if (port == 0xBB) {
      gfx_addr_high = val;
      return;
    }
    if (port == 0xBA && (gfx_port_ctrl & 0x08)) {
      uint16_t ext_addr = mem[0x7FEE] | (mem[0x7FEF] << 8);
      if (ext_addr < 0x1800) gfx_vram[ext_addr] = val;
      return;
    }
  } else if (gfx_mode == 2) {
    if (port == 0xB8) {
      krt_port_b8 = val;
      gfx_port_ctrl = 0x00;
      return;
    }
  } else {
    // Wenn Grafikmodul (F8) AUS -> Port 0xB8 steuert bei Bedarf die KRT-Bänke:
    if (port == 0xB8) {
      krt_port_b8 = val;
      return;
    }
  }

  // CTC Kanal 0 (Port 0x80): Tongenerator-Teiler / Steuerwort
  if (port == 0x80) {
    last_ctc0_ms = millis();
    if (ctc0_wait_tc) {
      ctc0_tc = val;
      ctc0_wait_tc = false;
      ctc0_running = true;
      sound_active = true;
      updateKC87Sound();
    } else if ((val & 0x05) == 0x05) {
      ctc0_prescaler = (val & 0x20) ? 256 : 16;
      ctc0_wait_tc = true;
    } else if ((val & 0x03) == 0x03) {
      ctc0_running = false;
      sound_active = false;
      updateKC87Sound();
    }
  }

  // PIO 1 Port A (Port 0x88): Bit 7 = 0 öffnet Lautsprecher-Gate
  if (port == 0x88) {
    bool tone_requested = (mem[0x006A] > 0) || ((millis() - last_ctc0_ms) <= 60);
    bool new_sound = ((val & 0x80) == 0) && tone_requested;
    if (new_sound != sound_active) {
      sound_active = new_sound;
      updateKC87Sound();
    }
  }


  uint64_t pins = Z80_IORQ | Z80_WR | (address & 0xFFFF);
  Z80_SET_DATA(pins, val);
  tickPeripherals(pins);
}



// --- 3. KC-87 Tastaturmatrix initialisieren ---
void initKC87Keyboard() {
  kbd_init(&kbd, 5);
  kbd_register_modifier(&kbd, 0, 0, 7); // Shift = Spalte 0, Zeile 7
  const char* keymap =
    "01234567" "89:;,=.?" "@ABCDEFG" "HIJKLMNO"
    "PQRSTUVW" "XYZ   ^ " "        " "        "
    "_!\"#$%&'" "()*+<->/" " abcdefg" "hijklmno"
    "pqrstuvw" "xyz     " "        " "        ";
  for (int shift = 0; shift < 2; shift++) {
    for (int line = 0; line < 8; line++) {
      for (int col = 0; col < 8; col++) {
        int c = keymap[shift * 64 + line * 8 + col];
        if (c != 0x20) {
          kbd_register_key(&kbd, c, col, line, shift ? 1 : 0);
        }
      }
    }
  }

  kbd_register_key(&kbd, 0x03, 6, 6, 0); // STOP
  kbd_register_key(&kbd, 0x08, 0, 6, 0); // Cursor Links
  kbd_register_key(&kbd, 0x09, 1, 6, 0); // Cursor Rechts
  kbd_register_key(&kbd, 0x0A, 2, 6, 0); // Cursor Runter
  kbd_register_key(&kbd, 0x0B, 3, 6, 0); // Cursor Hoch
  kbd_register_key(&kbd, 0x0D, 5, 6, 0); // ENTER
  kbd_register_key(&kbd, 0x1B, 4, 6, 0); // ESC
  kbd_register_key(&kbd, 0x20, 7, 6, 0); // SPACE
}


void renderKC87Screen() {

  if (help_menu_active) {
    renderHelpMenu();
    return;
  }

  bool krt_active = (gfx_mode == 2) && ((krt_port_b8 & 0x18) != 0);

  if (gfx_mode == 1 && (gfx_port_ctrl & 0x08)) {
    // Modus 1: Robotron-Grafik (256 x 192 Pixel, zentriert mit 16 Bytes Rand)
    uint8_t bg = kc87_to_vga16[gfx_port_ctrl & 0x07];
    uint8_t fg = kc87_to_vga16[(gfx_port_ctrl >> 4) & 0x07];
    if (fg == bg) fg = 10;
    uint8_t border_pair = (bg << 4) | bg;

    for (int y = 0; y < 192; y++) {
      uint8_t *line = DisplayController.getScanline(4 + y);
      uint8_t *row_ptr = &gfx_vram[y * 32];

      memset(line, border_pair, 16);
      for (int col = 0; col < 32; col++) {
        uint8_t bits = row_ptr[col];
        int dst = 16 + (col * 4);
        line[dst + 0] = (((bits & 0x80) ? fg : bg) << 4) | ((bits & 0x40) ? fg : bg);
        line[dst + 1] = (((bits & 0x20) ? fg : bg) << 4) | ((bits & 0x10) ? fg : bg);
        line[dst + 2] = (((bits & 0x08) ? fg : bg) << 4) | ((bits & 0x04) ? fg : bg);
        line[dst + 3] = (((bits & 0x02) ? fg : bg) << 4) | ((bits & 0x01) ? fg : bg);
      }
      memset(line + 144, border_pair, 16);
    }
  } else if (krt_active) {
    // Modus 2: KRT-Vollgrafik über 8 Bänke (320 x 192 Pixel, Bit 7..0 von links nach rechts)
    for (int char_y = 0; char_y < 24; char_y++) {
      int row_off = char_y * 40;
      for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
        uint8_t *line = DisplayController.getScanline(4 + (char_y << 3) + glyph_y);
        uint8_t *bank_ptr = &krt_vram[(glyph_y << 10) + row_off];

        for (int col = 0; col < 40; col++) {
          uint8_t bits = bank_ptr[col];
          uint8_t attr = vram[row_off + col];
          uint8_t bg = kc87_to_vga16[attr & 0x07];
          uint8_t fg;

          if (color16_mode) {
            uint8_t fg_idx = ((attr & 0x80) >> 4) | ((attr >> 4) & 0x07);
            fg = kc87_to_vga16[fg_idx];
          } else {
            fg = kc87_to_vga16[(attr >> 4) & 0x07];
          }
          if (fg == bg) fg = 10;

          int dst = col * 4;
          line[dst + 0] = (((bits & 0x80) ? fg : bg) << 4) | ((bits & 0x40) ? fg : bg);
          line[dst + 1] = (((bits & 0x20) ? fg : bg) << 4) | ((bits & 0x10) ? fg : bg);
          line[dst + 2] = (((bits & 0x08) ? fg : bg) << 4) | ((bits & 0x04) ? fg : bg);
          line[dst + 3] = (((bits & 0x02) ? fg : bg) << 4) | ((bits & 0x01) ? fg : bg);
        }
      }
    }
  } else {
    // Standard 40x24 Textmodus:
    for (int char_y = 0; char_y < 24; char_y++) {
      int row_off = char_y * 40;
      for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
        uint8_t *line = DisplayController.getScanline(4 + (char_y << 3) + glyph_y);
        for (int col = 0; col < 40; col++) {
          uint8_t bits;
          uint8_t ch = vram[0x0400 + row_off + col];
          if (col == ((int)mem[0x002B] - 1) && char_y == ((int)mem[0x002C] - 1)) {
            uint8_t bg_ch = mem[0x0029];
            uint8_t clean_bg = (bg_ch != 0xC3 && bg_ch != 0x00 && bg_ch != 0x7F && bg_ch != 0xFF) ? bg_ch : 0x20;
            if ((mem[0x0027] & 0x80) == 0) {
              ch = 0x7F;
            } else {
              ch = clean_bg;
            }
          }
          bits = fast_font[(ch << 3) + glyph_y];

          uint8_t attr = vram[row_off + col];
          uint8_t bg = kc87_to_vga16[attr & 0x07];
          uint8_t fg;

          if (color16_mode) {
            uint8_t fg_idx = ((attr & 0x80) >> 4) | ((attr >> 4) & 0x07);
            fg = kc87_to_vga16[fg_idx];
          } else {
            fg = kc87_to_vga16[(attr >> 4) & 0x07];
            if ((attr & 0x80) && ((millis() / 500) & 1)) {
              fg = bg;
            }
          }

          int dst = col * 4;
          line[dst + 0] = (((bits & 0x80) ? fg : bg) << 4) | ((bits & 0x40) ? fg : bg);
          line[dst + 1] = (((bits & 0x20) ? fg : bg) << 4) | ((bits & 0x10) ? fg : bg);
          line[dst + 2] = (((bits & 0x08) ? fg : bg) << 4) | ((bits & 0x04) ? fg : bg);
          line[dst + 3] = (((bits & 0x02) ? fg : bg) << 4) | ((bits & 0x01) ? fg : bg);
        }
      }
    }
  }

  // OSD-Einblendung oben rechts (z. B. beim Umschalten mit F6/F7/F8):
  if (millis() < osd_until_ms && osd_text[0] != '\0') {
    int len = strlen(osd_text);
    int start_col = 40 - len;
    if (start_col < 0) start_col = 0;
    uint8_t fg = 15; // Weiß
    uint8_t bg = 4;  // Dunkelblau (invers hervorgehoben)

    for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
      uint8_t *line = DisplayController.getScanline(4 + glyph_y);
      for (int i = 0; i < len && (start_col + i) < 40; i++) {
        uint8_t bits = fast_font[((uint8_t)osd_text[i] << 3) + glyph_y];
        int dst = (start_col + i) * 4;
        line[dst + 0] = (((bits & 0x80) ? fg : bg) << 4) | ((bits & 0x40) ? fg : bg);
        line[dst + 1] = (((bits & 0x20) ? fg : bg) << 4) | ((bits & 0x10) ? fg : bg);
        line[dst + 2] = (((bits & 0x08) ? fg : bg) << 4) | ((bits & 0x04) ? fg : bg);
        line[dst + 3] = (((bits & 0x02) ? fg : bg) << 4) | ((bits & 0x01) ? fg : bg);
      }
    }
  }
}

// --- SD-Karten-Laderoutine (.kcc / .tap / .sss) & F12-Menü ---
bool loadKC87File(const String &filename) {
  File f = SD.open(filename, FILE_READ);
  if (!f) return false;

  size_t fsize = f.size();
  if (fsize < 32) {
    f.close();
    return false;
  }

  std::vector<uint8_t> buf(fsize);
  f.read(buf.data(), fsize);
  f.close();

  // 1. Prüfen auf .tap-Signatur ("KC-TAPE by AF. ") bei Offset 0 oder Offset 1 (nach 0xC3)
  int tap_sig_off = -1;
  for (size_t i = 0; i < 16 && (i + 15) < fsize; i++) {
    if (memcmp(buf.data() + i, "KC-TAPE by AF. ", 15) == 0) {
      tap_sig_off = (int)i;
      break;
    }
  }

  bool has_header = false;
  size_t hdr_off = 0;
  std::vector<uint8_t> clean_data;

  if (tap_sig_off >= 0) {
    // Nach "KC-TAPE by AF." (14 Bytes) aktiv das Startbyte des ersten Blocks (0x00 oder 0x01) suchen:
    size_t pos = tap_sig_off + 14;
    while (pos < fsize && pos < (size_t)(tap_sig_off + 20) && buf.at(pos) != 0x00 && buf.at(pos) != 0x01) {
      pos++;
    }
    if (pos + 2 > fsize) return false;

    // Prüfen, ob Block 0x00 (128-Byte-Vorspann, z.B. bei .COM / Maschinencode) am Anfang steht:
    if (buf.at(pos) == 0x00 && pos + 128 <= fsize) {
      has_header = true;
      hdr_off = pos + 1;
      size_t hdr_block_len = ((pos + 128) < fsize && buf.at(pos + 128) == 0x01) ? 128 : 129;
      pos += hdr_block_len;
    }

    // Datenblöcke entpacken: Nur Block 1 nach 0xC3 hat 127 Bytes, ab Block 2 sind es 128 Bytes!
    uint8_t expected_blk = 1;
    while (pos + 1 < fsize) {
      bool is_last_block = ((fsize - pos) <= 135);

      if (expected_blk > 1) {
        // 1. Standard-Raster (128 Datenbytes -> Marker an pos + 1) prüfen:
        if ((pos + 1) < fsize &&
            (buf.at(pos + 1) == expected_blk || (is_last_block && buf.at(pos + 1) == 0xFF))) {
          clean_data.push_back(buf.at(pos++));
        }
        // 2. 127-Byte-Ausnahme (Marker direkt an pos + 0) prüfen:
        else if (buf.at(pos) == expected_blk || (is_last_block && buf.at(pos) == 0xFF)) {
        }
      }

      uint8_t blk_no = buf.at(pos++);
      if (is_last_block) {
        size_t rem = min((size_t)128, fsize - pos);
        clean_data.insert(clean_data.end(), buf.begin() + pos, buf.begin() + pos + rem);
        break;
      }

      size_t chunk = min((size_t)127, fsize - pos);
      clean_data.insert(clean_data.end(), buf.begin() + pos, buf.begin() + pos + chunk);
      pos += chunk;

      // Normales 8-Bit-Hochzählen bis 0xFE (254), danach 0x01 (oder 0xFF)
      expected_blk = (blk_no == 0xFE) ? 0x01 : (uint8_t)(blk_no + 1);
    }
  } else {
    // Reines .kcc / .sss ohne TAPE-Signatur
    has_header = true;
    hdr_off = 0;
    clean_data.assign(buf.begin() + 128, buf.end());
  }

  char prog_name[9] = {0};
  char prog_ext[4]  = {0};
  uint8_t  args       = 0;
  uint16_t load_addr  = 0x0401;
  uint16_t end_addr   = 0;
  uint16_t start_addr = 0;

  if (has_header) {
    // 128-Byte-Vorspann auch in den originalen KC-87-OS-Kassettenpuffer (0x0080) legen:
    memcpy(&mem[0x0080], &buf[hdr_off], min((size_t)128, fsize - hdr_off));

    memcpy(prog_name, &buf[hdr_off + 0], 8);
    memcpy(prog_ext,  &buf[hdr_off + 8], 3);
    args       = buf.at(hdr_off + 0x10);
    load_addr  = buf.at(hdr_off + 0x11) | (buf.at(hdr_off + 0x12) << 8);
    end_addr   = buf.at(hdr_off + 0x13) | (buf.at(hdr_off + 0x14) << 8);
    start_addr = buf.at(hdr_off + 0x15) | (buf.at(hdr_off + 0x16) << 8);

    if (load_addr < 0x0100 || load_addr >= 0xC000) {
      load_addr  = buf.at(hdr_off + 0x10) | (buf.at(hdr_off + 0x11) << 8);
      end_addr   = buf.at(hdr_off + 0x12) | (buf.at(hdr_off + 0x13) << 8);
      start_addr = buf.at(hdr_off + 0x14) | (buf.at(hdr_off + 0x15) << 8);
      args       = buf.at(hdr_off + 0x16);
    }

    Serial.printf("HEADER: %s.%s | Args=%d | Load=0x%04X End=0x%04X Start=0x%04X\n",
                  prog_name, prog_ext, args, load_addr, end_addr, start_addr);
  }

  // 2. KC-87 BASIC-Programm (3x 0xD3) erkennen -> 13 Bytes Header (3x D3 + 8 Name + 2 Länge) überspringen
  bool is_basic_prg = false;
  size_t data_start = 0;

  if (clean_data.size() >= 18 && clean_data.at(0) == 0xD3 && clean_data.at(1) == 0xD3) {
    is_basic_prg = true;
    load_addr    = 0x0401;
    data_start   = (clean_data.at(2) == 0xD3) ? 13 : 12; // Überspringt 3x D3 + "MESSDEMO" + 2 Längenbytes!
  }

  size_t avail_bytes = (clean_data.size() > data_start) ? (clean_data.size() - data_start) : 0;
  size_t copy_len    = (!is_basic_prg && end_addr >= load_addr) ? (end_addr - load_addr + 1) : avail_bytes;
  if (copy_len > avail_bytes) copy_len = avail_bytes;
  if ((uint32_t)load_addr + copy_len > 0xC000) copy_len = 0xC000 - load_addr;

  memcpy(&mem[load_addr], clean_data.data() + data_start, copy_len);

  // 3. Exaktes BASIC-Programmende (nach den 0x00 0x00 Endmarkern) finden & alle HC-BASIC-Zeiger aktualisieren!
  if (is_basic_prg || load_addr == 0x0401) {
    uint16_t ptr = 0x0401;
    while (ptr >= 0x0401 && ptr < 0xB000) {
      uint16_t next_ptr = mem[ptr] | (mem[ptr + 1] << 8);
      if (next_ptr == 0x0000) {
        ptr += 2;
        break;
      }
      if (next_ptr <= ptr || next_ptr >= 0xB000) {
        ptr = load_addr + copy_len;
        break;
      }
      ptr = next_ptr;
    }
    uint16_t basic_end = ptr;

    // Offizielle HC-BASIC Zeiger (VARTAB, ARYTAB, STREND) an 0x03D7..0x03DC:
    mem[0x03D7] = basic_end & 0xFF; mem[0x03D8] = (basic_end >> 8) & 0xFF;
    mem[0x03D9] = basic_end & 0xFF; mem[0x03DA] = (basic_end >> 8) & 0xFF;
    mem[0x03DB] = basic_end & 0xFF; mem[0x03DC] = (basic_end >> 8) & 0xFF;
  }

  // 4. Jedes Programm mit gültiger Startadresse (weder 0x0000 noch 0xFFFF) direkt starten!

  if (has_header && !is_basic_prg && start_addr >= 0x0100 && start_addr < 0xF000) {
    cpu.setPC(start_addr);
  }
  /*
    Serial.printf("[LOAD] %s | Name='%s.%s' | Load=0x%04X End=0x%04X Start=0x%04X Args=%d | RAM[Load]=%02X %02X %02X %02X\n",
                  filename.c_str(), prog_name, prog_ext, load_addr, end_addr, start_addr, args,
                  mem[load_addr], mem[load_addr + 1], mem[load_addr + 2], mem[load_addr + 3]);
  */

  return true;
}

void drawMenuText(int col, int row, const char* text, uint8_t attr) {
  for (int i = 0; text[i] != 0 && (col + i) < 40; i++) {
    int offset = row * 40 + col + i;
    vram[0x0400 + offset] = (uint8_t)text[i]; // Zeichen-RAM (entspricht 0xEC00)
    vram[offset]          = attr;             // Farb-RAM (entspricht 0xE800)
  }
}


void openSDFileMenu() {
  // 1. Aktuellen Bildschirm & Cursor sichern
  uint8_t saved_scr[0x0400];
  uint8_t saved_col[0x0400];
  uint8_t saved_curs = mem[0x0027];
  uint8_t saved_gfx = gfx_port_ctrl;
  gfx_port_ctrl &= ~0x40;
  memcpy(saved_scr, &vram[0x0400], 0x0400);//memcpy(saved_scr, &mem[0xEC00], 0x0400);
  memcpy(saved_col, &vram[0x0000], 0x0400);//memcpy(saved_col, &mem[0xE800], 0x0400);
  //mem[0x0027] = 0; // Cursor im Menü ausblenden

  // 2. Menürahmen SOFORT zeichnen und auf den VGA-Monitor bringen!
  for (int r = 2; r <= 21; r++) {
    drawMenuText(3, r, "                                  ", 0x74);
  }
  drawMenuText(4, 3, "KC 87 SD-KARTE (.KCC/.TAP/.SSS)", 0x34); // Gelb auf Blau
  drawMenuText(4, 5, "Lese SD-Karte...", 0x74);
  drawMenuText(4, 20, "HOCH/RUNTER | ENTER:LADEN | ESC", 0x64); // Cyan auf Blau
  renderKC87Screen();

  // 3. ERST JETZT die microSD-Karte mounten und Verzeichnis einlesen
  std::vector<String> files;
  if (!sd_ready) {
    sd_ready = SD.begin(SD_CS_PIN, sdSPI);
  }
  if (sd_ready) {
    File dir = SD.open("/KC87");
    if (dir && dir.isDirectory()) {
      File entry = dir.openNextFile();
      while (entry) {
        if (!entry.isDirectory()) {
          String name = String(entry.name());
          // Sicherstellen, dass nur der reine Dateiname extrahiert wird
          int slash = name.lastIndexOf('/');
          if (slash >= 0) name = name.substring(slash + 1);

          String lower = name;
          lower.toLowerCase();
          if (!name.startsWith(".") &&
              (lower.endsWith(".kcc") || lower.endsWith(".tap") || lower.endsWith(".sss") || lower.endsWith(".com"))) {
            files.push_back("/KC87/" + name);
          }
        }
        entry.close();
        entry = dir.openNextFile();
      }
      dir.close();
    }
  }

  int sel = 0;
  int scroll = 0;
  auto kb = PS2Controller.keyboard();
  bool done = false;
  bool loaded_ok = false;

  while (!done) {
    // Dateiliste zeichnen (14 Zeilen sichtbar)
    for (int i = 0; i < 14; i++) {
      int idx = scroll + i;
      char line[35];
      memset(line, ' ', 34);
      line[34] = 0;
      if (!sd_ready) {
        if (i == 0) snprintf(line, sizeof(line), "Keine SD-Karte erkannt!");
      } else if (files.empty()) {
        if (i == 0) snprintf(line, sizeof(line), "Keine .kcc/.tap Dateien im Root");
      } else if (idx < (int)files.size()) {
        String disp = files[idx].substring(1); // Führendes '/' entfernen
        snprintf(line, sizeof(line), "%c %-31s", (idx == sel ? '>' : ' '), disp.c_str());
      }
      uint8_t attr = (idx == sel && !files.empty()) ? 0x07 : 0x74; // Ausgewählt: Schwarz auf Weiß
      drawMenuText(4, 5 + i, line, attr);
    }
    renderKC87Screen();

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;
      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F12) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        if (sel < scroll) scroll = sel;
      } else if (vk == fabgl::VK_DOWN && sel + 1 < (int)files.size()) {
        sel++;
        if (sel >= scroll + 14) scroll = sel - 13;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && !files.empty()) {
        loaded_ok = loadKC87File(files[sel]);
        done = true;
      }
    }
    delay(15);
  }

  // Vorherigen Bildschirm & Cursor wiederherstellen
  memcpy(&vram[0x0400], saved_scr, 0x0400);//memcpy(&mem[0xEC00], saved_scr, 0x0400);
  memcpy(&vram[0x0000], saved_col, 0x0400);//memcpy(&mem[0xE800], saved_col, 0x0400);
  mem[0x0027] = saved_curs;
  gfx_port_ctrl = saved_gfx;
  renderKC87Screen();
}

void saveKC87BasicToSD() {
  // 1. Prüfen, ob ein BASIC-Programm ab 0x0401 im Speicher liegt
  uint8_t saved_gfx = gfx_port_ctrl;
  gfx_port_ctrl &= ~0x40;
  uint16_t first_ptr = mem[0x0401] | (mem[0x0402] << 8);
  if (first_ptr < 0x0405 || first_ptr >= 0xBFFF) {
    uint8_t saved_scr[40], saved_col[40];
    memcpy(saved_scr, &vram[0x0400], 40);
    memcpy(saved_col, &vram[0x0000], 40);
    drawMenuText(0, 0, " Kein BASIC-Programm im Speicher!       ", 0x71);
    renderKC87Screen();
    delay(1200);
    memcpy(&vram[0x0400], saved_scr, 40);
    memcpy(&vram[0x0000], saved_col, 40);
    renderKC87Screen();
    return;
  }

  // 2. Exaktes Programmende aus dem HC-BASIC-Zeiger VARTAB (0x03D7..0x03D8) ermitteln
  uint16_t end_addr = mem[0x03D7] | (mem[0x03D8] << 8);
  if (end_addr <= 0x0403 || end_addr > 0xBFFF) {
    uint16_t ptr = 0x0401;
    while (ptr >= 0x0401 && ptr < 0xBFFF) {
      uint16_t nxt = mem[ptr] | (mem[ptr + 1] << 8);
      if (nxt == 0x0000) {
        end_addr = ptr + 2;
        break;
      }
      if (nxt <= ptr || nxt >= 0xBFFF) {
        end_addr = ptr;
        break;
      }
      ptr = nxt;
    }
  }
  uint16_t prg_len = end_addr - 0x0401;

  // 3. Bildschirm sichern & Namens-Eingabefenster öffnen
  uint8_t saved_scr[0x0400], saved_col[0x0400];
  uint8_t saved_curs = mem[0x0027];
  memcpy(saved_scr, &vram[0x0400], 0x0400);
  memcpy(saved_col, &vram[0x0000], 0x0400);
  mem[0x0027] = 0;

  for (int r = 8; r <= 14; r++) {
    drawMenuText(4, r, "                                ", 0x74);
  }
  drawMenuText(5, 9,  "BASIC SPEICHERN (/KC87/*.TAP)", 0x34);
  drawMenuText(5, 13, "ENTER:SPEICHERN | ESC:ABBRUCH", 0x64);

  char name_buf[9] = "PROG01";
  int len = 6;
  auto kb = PS2Controller.keyboard();
  bool do_save = false;
  bool done = false;

  while (!done) {
    char line[41];
    snprintf(line, sizeof(line), "Name (max. 8): %-8s_        ", name_buf);
    drawMenuText(5, 11, line, 0x07);
    renderKC87Screen();

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;
      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F11) {
        done = true;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && len > 0) {
        do_save = true;
        done = true;
      } else if (vk == fabgl::VK_BACKSPACE && len > 0) {
        name_buf[--len] = 0;
      } else {
        int ch = kb->virtualKeyToASCII(vk);
        if (ch >= 'a' && ch <= 'z') ch -= 32;
        if (((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') && len < 8) {
          name_buf[len++] = (char)ch;
          name_buf[len] = 0;
        }
      }
    }
    delay(15);
  }

  if (do_save) {
    if (!sd_ready) sd_ready = SD.begin(SD_CS_PIN, sdSPI);
    if (sd_ready) {
      if (!SD.exists("/KC87")) SD.mkdir("/KC87");
      String path = "/KC87/" + String(name_buf) + ".TAP";
      if (SD.exists(path)) SD.remove(path); // Alte Datei sauber ersetzen

      File f = SD.open(path, FILE_WRITE);
      if (f) {
        // 1. Standard-KC-TAPE-Signatur (16 Bytes: 0xC3 + "KC-TAPE by AF. ")
        const uint8_t tap_sig[16] = {
          0xC3, 'K', 'C', '-', 'T', 'A', 'P', 'E', ' ', 'b', 'y', ' ', 'A', 'F', '.', ' '
        };
        f.write(tap_sig, 16);

        // 2. Nutzdatenstrom zusammenstellen: 13-Byte-BASIC-Kennung + Programmbytes ab 0x0401
        std::vector<uint8_t> payload;
        payload.reserve(13 + prg_len);
        payload.push_back(0xD3);
        payload.push_back(0xD3);
        payload.push_back(0xD3);
        for (int i = 0; i < 8; i++) {
          payload.push_back((i < len) ? (uint8_t)name_buf[i] : ' ');
        }
        payload.push_back(prg_len & 0xFF);
        payload.push_back((prg_len >> 8) & 0xFF);
        payload.insert(payload.end(), &mem[0x0401], &mem[0x0401] + prg_len);

        // 3. In 128-Byte-Kassettenblöcke verpacken (Blocknummer 0x01..0xFE, letzter Block = 0xFF)
        size_t offset = 0;
        uint8_t blk_no = 1;
        while (offset < payload.size()) {
          size_t rem = payload.size() - offset;
          bool is_last = (rem <= 128) && (blk_no > 1);
          uint8_t marker = is_last ? 0xFF : blk_no;
          f.write(marker);

          uint8_t blk[128] = {0};
          size_t chunk = is_last ? rem : 128;
          memcpy(blk, payload.data() + offset, chunk);
          f.write(blk, 128);

          offset += chunk;
          blk_no = (blk_no == 0xFE) ? 1 : (blk_no + 1);
        }
        f.close();

        drawMenuText(5, 11, "Als .TAP gespeichert!           ", 0x24);
        renderKC87Screen();
        delay(900);
      }
    }
  }

  // 4. Vorherigen Bildschirm & Cursor wiederherstellen
  memcpy(&vram[0x0400], saved_scr, 0x0400);
  memcpy(&vram[0x0000], saved_col, 0x0400);
  mem[0x0027] = saved_curs;
  gfx_port_ctrl = saved_gfx;
  renderKC87Screen();
}




void openMemoryMonitor() {
  static uint16_t base_addr = 0x0401; // Startet standardmäßig am BASIC-Programmanfang
  uint8_t saved_gfx = gfx_port_ctrl;
  gfx_port_ctrl &= ~0x40;
  // Aktuellen Bildschirm & Cursor sichern
  uint8_t saved_scr[0x0400], saved_col[0x0400];
  uint8_t saved_curs = mem[0x0027];
  memcpy(saved_scr, &vram[0x0400], 0x0400);
  memcpy(saved_col, &vram[0x0000], 0x0400);
  mem[0x0027] = 0;

  bool done = false;
  auto kb = PS2Controller.keyboard();

  while (!done) {
    // Rahmen & Kopfzeile zeichnen
    drawMenuText(0, 0,  " KC 87 SPEICHERMONITOR (HEX / ASCII)    ", 0x34); // Gelb auf Blau
    drawMenuText(0, 1,  " ADDR  00 01 02 03 04 05 06 07  ASCII   ", 0x64); // Cyan auf Blau

    // 16 Zeilen à 8 Bytes anzeigen (Zeile 2..17)
    for (int row = 0; row < 16; row++) {
      uint16_t addr = base_addr + row * 8;
      char line[41];
      char ascii_str[9];
      uint8_t b[8];

      for (int i = 0; i < 8; i++) {
        b[i] = (uint8_t)readByte(nullptr, (addr + i) & 0xFFFF);
        ascii_str[i] = (b[i] >= 0x20 && b[i] <= 0x7E) ? (char)b[i] : '.';
      }
      ascii_str[8] = 0;

      snprintf(line, sizeof(line), " %04X: %02X %02X %02X %02X %02X %02X %02X %02X %s",
               addr, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], ascii_str);
      drawMenuText(0, 2 + row, line, (row == 0) ? 0x07 : 0x74); // Erste Zeile hervorgehoben
    }

    // Fußzeile / Hilfe
    drawMenuText(0, 18, "----------------------------------------", 0x64);
    drawMenuText(0, 19, "HOCH/RUNTER: +/-8  | LINKS/RECHTS: +/-80", 0x74);
    drawMenuText(0, 20, "G: ADRESSE (HEX)   | E: BYTE AENDERN    ", 0x74);
    drawMenuText(0, 21, "B: BASIC (0401)    | V: VRAM (EC00)     ", 0x74);
    drawMenuText(0, 22, "O: OS-ROM (F000)   | ESC/F9: SCHLIESSEN ", 0x34);
    drawMenuText(0, 23, "                                        ", 0x74);
    renderKC87Screen();

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;

      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F9) {
        done = true;
      } else if (vk == fabgl::VK_UP) {
        base_addr -= 8;
      } else if (vk == fabgl::VK_DOWN) {
        base_addr += 8;
      } else if (vk == fabgl::VK_LEFT || vk == fabgl::VK_PAGEUP) {
        base_addr -= 0x80;
      } else if (vk == fabgl::VK_RIGHT || vk == fabgl::VK_PAGEDOWN) {
        base_addr += 0x80;
      } else {
        int ch = kb->virtualKeyToASCII(vk);
        if (ch >= 'a' && ch <= 'z') ch -= 32;

        if (ch == 'B') base_addr = 0x0401;      // Schnellzugriff BASIC-RAM
        else if (ch == 'V') base_addr = 0xEC00; // Schnellzugriff Video-RAM
        else if (ch == 'O') base_addr = 0xF000; // Schnellzugriff OS-ROM
        else if (ch == 'G' || ch == 'E') {
          // 4-stellige Hex-Adresse (bei G) oder 2-stelligen Hex-Wert (bei E) einlesen
          int max_digits = (ch == 'G') ? 4 : 2;
          char hex_buf[5] = {0};
          int hlen = 0;
          bool sub_done = false;

          while (!sub_done) {
            char prompt[41];
            if (ch == 'G')
              snprintf(prompt, sizeof(prompt), " Neue Adresse (4 Hex): %-4s_            ", hex_buf);
            else
              snprintf(prompt, sizeof(prompt), " Wert fuer %04X (2 Hex): %-2s_            ", base_addr, hex_buf);
            drawMenuText(0, 23, prompt, 0x71); // Weiß auf Rot
            renderKC87Screen();

            while (kb->virtualKeyAvailable()) {
              bool sdown;
              auto svk = kb->getNextVirtualKey(&sdown);
              if (!sdown) continue;
              if (svk == fabgl::VK_ESCAPE) {
                sub_done = true;
              } else if ((svk == fabgl::VK_RETURN || svk == fabgl::VK_KP_ENTER) && hlen > 0) {
                uint16_t val = (uint16_t)strtoul(hex_buf, nullptr, 16);
                if (ch == 'G') base_addr = val;
                else           writeByte(nullptr, base_addr, val & 0xFF);
                sub_done = true;
              } else if (svk == fabgl::VK_BACKSPACE && hlen > 0) {
                hex_buf[--hlen] = 0;
              } else {
                int sch = kb->virtualKeyToASCII(svk);
                if (sch >= 'a' && sch <= 'z') sch -= 32;
                if (((sch >= '0' && sch <= '9') || (sch >= 'A' && sch <= 'F')) && hlen < max_digits) {
                  hex_buf[hlen++] = (char)sch;
                  hex_buf[hlen] = 0;
                }
              }
            }
            delay(15);
          }
        }
      }
    }
    delay(15);
  }

  // Ursprünglichen KC-87-Bildschirm & Cursor wiederherstellen
  memcpy(&vram[0x0400], saved_scr, 0x0400);
  memcpy(&vram[0x0000], saved_col, 0x0400);
  mem[0x0027] = saved_curs;
  gfx_port_ctrl = saved_gfx;
  renderKC87Screen();
}


void renderHelpMenu() {
  const char* lines[24] = {
    "+--------------------------------------+",
    "|     ESP32-KC-87  TASTENBELEGUNG      |",
    "+--------------------------------------+",
    "|  F1         : BASIC -> LIST          |",
    "|  SHIFT+F1   : HILFE AN / AUS         |",
    "|  F2         : BASIC -> RUN           |",
    "|  F3         : GRAFIKMODUS (0/1/2)    |",
    "|  F4         :                        |",
    "|  F5         : CPU-TAKT (2.45/5.8MHZ) |",
    "|  F6         : 16/8 FARBEN+BLINKEN    |",
    "|  F7         :                        |",
    "|  F8         : GRAFIK-SYMBOLE AN/AUS  |",
    "|  F9         : HEX-MONITOR            |",
    "|  SHIFT+F10  : KALT- / WARMSTART      |",
    "|  F12        : SD-KARTEN-MENU         |",
    "+--------------------------------------+",
    "|           GRAFIK-HINWEISE            |",
    "+--------------------------------------+",
    "|  MODUS 1 (ROBOTRON    256x192)       |",
    "|  MODUS 2 (KRT/POHLERS 320x192)       |",
    "|  -> BASIC (MEMORY END: 32000)        |",
    "|                                      |",
    "| [ESC] oder [Shift+F1] = Schliessen   |",
    "+--------------------------------------+"
  };

  for (int char_y = 0; char_y < 24; char_y++) {
    // Kopfzeilen cyan auf blau, Rest weiss auf dunkelblau
    uint8_t fg = (char_y == 1 || char_y == 16) ? 14 : (char_y == 22 ? 10 : 15);
    uint8_t bg = 4;

    for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
      uint8_t *line = DisplayController.getScanline(4 + (char_y << 3) + glyph_y);
      for (int col = 0; col < 40; col++) {
        uint8_t ch = (uint8_t)lines[char_y][col];
        uint8_t bits = fast_font[(ch << 3) + glyph_y];
        int dst = col * 4;
        line[dst + 0] = (((bits & 0x80) ? fg : bg) << 4) | ((bits & 0x40) ? fg : bg);
        line[dst + 1] = (((bits & 0x20) ? fg : bg) << 4) | ((bits & 0x10) ? fg : bg);
        line[dst + 2] = (((bits & 0x08) ? fg : bg) << 4) | ((bits & 0x04) ? fg : bg);
        line[dst + 3] = (((bits & 0x02) ? fg : bg) << 4) | ((bits & 0x01) ? fg : bg);
      }
    }
  }
}


// Lädt Mega-ROM (einmalig ins PSRAM) und stellt den gewählten Grafik-Treiber (KRT / Robotron) her
void initKC87ROMsAndGfx(bool reload_sd_roms = false) {
  // 1. KRT-Grafiktreiber (Modus 2) in den oberen RAM (0x8D60) kopieren & EOR setzen
  if (gfx_mode == 2) {
    memcpy_P(&mem[0x8D60], grafp_rom_bin, sizeof(grafp_rom_bin));
    mem[0x0036] = 0x00;
    mem[0x0037] = 0xC0;
  }

  // 2. Mega-ROM-Modul (2,5 MB) ins PSRAM laden (falls noch nicht geladen oder explizit angefordert)
  if (sd_ready && psramFound() && (megarom_psram == nullptr || reload_sd_roms)) {
    const char* paths[] = { "/KC87/megarom1.bin", "/KC87/MEGAROM1.BIN" };
    for (int i = 0; i < 2; i++) {
      if (SD.exists(paths[i])) {
        File f = SD.open(paths[i], FILE_READ);
        if (f) {
          size_t fsize = f.size();
          if (megarom_psram == nullptr) {
            megarom_psram = (uint8_t*)ps_malloc(fsize);
          }
          if (megarom_psram) {
            size_t read_bytes = f.read(megarom_psram, fsize);
            if (read_bytes == fsize) {
              megarom_size    = fsize;
              megarom_enabled = true;
            } else {
              free(megarom_psram);
              megarom_psram   = nullptr;
              megarom_enabled = false;
            }
          }
          f.close();
        }
        break;
      }
    }
  }

  // Mega-ROM-Bank & Schaltzustand auf Einschalt-Default zurücksetzen
  if (megarom_psram != nullptr) {
    megarom_hw_off = false;
    megarom_bank   = 0;
  }
}

void setup() {
  Serial.begin(115200);

  ledcSetup(0, 1000, 8);
  ledcAttachPin(KC87_AUDIO_PIN, 0);
  ledcWriteTone(0, 0);

  memset(mem, 0, sizeof(mem));
  Serial.printf("Freier ESP32-RAM: %u Bytes (%.1f KB) | Min. frei: %u Bytes\n",
                ESP.getFreeHeap(),
                ESP.getFreeHeap() / 1024.0f,
                ESP.getMinFreeHeap());

  // Peripherie & Tastatur initialisieren
  z80pio_init(&pio1);
  z80pio_init(&pio2);
  z80ctc_init(&ctc);
  initKC87Keyboard();

  // PS/2  & VGA starten
  Keyboard.begin(GPIO_NUM_33, GPIO_NUM_32);
  PS2Controller.keyboard() -> setLayout(&fabgl::GermanLayout);

  DisplayController.begin();
  DisplayController.setResolution(VGA_320x200_70Hz);
  for (int y = 0; y < 200; y++) {
    memset(DisplayController.getScanline(y), 0, 160);
  }

  // Reset-Sprung an 0x0000 -> 0xF000 setzen & Z80 starten
  mem[0] = 0xC3; // Opcode JP
  mem[1] = 0x00; // Low-Byte 0xF000
  mem[2] = 0xF0; // High-Byte 0xF000

  cpu.setCallbacks(nullptr, readByte, writeByte, readWord, writeWord, readIO, writeIO);

  // microSD-Karte auf Olimex ESP32-SBC-FabGL initialisieren
  sdSPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, sdSPI)) {
    sd_ready = true;
    Serial.println("microSD-Karte erfolgreich gemountet!");
  } else {
    Serial.println("Keine microSD-Karte gefunden.");
  }

  if (sd_ready) {
    if (!SD.exists("/KC87")) SD.mkdir("/KC87");
    if (!SD.exists("/KC87")) SD.mkdir("/KC87");
    vdip.begin(true);
  }

  initKC87ROMsAndGfx(true);

  /*
    //wenn Krt-Grafik als standard ausgewählt wurde, muss der treiber in den RAM
    if (gfx_mode == 2) {
    memcpy_P(&mem[0x8D60], grafp_rom_bin, sizeof(grafp_rom_bin));
    mem[0x0036] = 0x00;
    mem[0x0037] = 0xC0;
    }

    if (psramFound()) {
    const char* paths[] = { "/KC87/megarom1.bin", "/KC87/MEGAROM1.BIN"};
    for (int i = 0; i < 4; i++) {
      if (SD.exists(paths[i])) {
        File f = SD.open(paths[i], FILE_READ);
        if (f) {
          megarom_size = f.size();
          megarom_psram = (uint8_t*)ps_malloc(megarom_size);
          if (megarom_psram) {
            size_t read_bytes = f.read(megarom_psram, megarom_size);
            if (read_bytes == megarom_size) {
              megarom_enabled = true;
              megarom_hw_off = false;
              megarom_bank = 0;
              Serial.printf("Mega-ROM (%u KB) komplett in PSRAM geladen!\n", megarom_size / 1024);
            } else {
              free(megarom_psram);
              megarom_psram = nullptr;
            }
          }
          f.close();
        }
        break;
      }
    }
    } else {
    Serial.println("Kein PSRAM aktiviert (Tools -> PSRAM -> Enabled prüfen!).");
    }*/

  // Originalgetreuer KC-87 Einschalt-Zeichensalat (uninitialisiertes Video-RAM simulieren)
  for (int i = 0; i < 0x0800; i++) {
    vram[i] = (uint8_t)esp_random(); // Zufällige Zeichen (0x400..0x7FF) & Zufallsfarben (0x000..0x3FF)
  }
  renderKC87Screen();
  delay(1500); // 2000 ms auf dem Monitor sichtbar lassen, bevor das OS den Bildschirm löscht!

  cpu.reset();
}



void loop() {
  static bool key_irq_pending = false;
  static bool wait_enter_release = false;
  auto kb = PS2Controller.keyboard();

  while (kb->virtualKeyAvailable()) {
    bool down;
    auto vk = kb->getNextVirtualKey(&down);
    int ascii = 0;
    if (vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) ascii = 0x0D;
    else if (vk == fabgl::VK_BACKSPACE || vk == fabgl::VK_LEFT) ascii = 0x08;
    else if (vk == fabgl::VK_RIGHT) ascii = 0x09;
    else if (vk == fabgl::VK_DOWN) ascii = 0x0A;
    else if (vk == fabgl::VK_UP) ascii = 0x0B;
    else if (vk == fabgl::VK_ESCAPE) ascii = 0x03;                      //das gleiche wie Ctrl+C

    else ascii = kb->virtualKeyToASCII(vk);

    if (ascii > 0) {
      if (down) {
        kbd_key_down(&kbd, ascii);
        bool is_shift = kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT);
        uint8_t kc_char = (uint8_t)ascii;
        // KC-87 Tastaturlogik: Ohne Shift = GROSS ('A'-'Z'), mit Shift = klein ('a'-'z')!
        if (kc_char >= 'a' && kc_char <= 'z' && !is_shift) {
          kc_char -= 32; // Ohne Shift -> Großbuchstabe
        } else if ((kc_char >= 'A' && kc_char <= 'Z') && (is_shift || kc_capslock_mode)) {
          kc_char += 32; // Mit Shift -> Kleinbuchstabe
        }
        // Wenn GRAPHIC aktiv ist -> Bit 7 setzen (ASCII + 128) für alle druckbaren Tasten!
        if (kc_graphic_mode && kc_char >= 0x20 && kc_char <= 0x7E) {
          kc_char |= 0x80;
        }
        mem[0x0025] = kc_char;
        mem[0x0024] = kc_char;
        key_irq_pending = true;
      } else {
        kbd_key_up(&kbd, ascii);
        mem[0x0024] = 0;
      }
    }


    if (vk == fabgl::VK_F1 && down) {                                       // F1 = LIST
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        help_menu_active = !help_menu_active;
      } else {

        const char* cmd = "LIST\r";
        for (int i = 0; cmd[i] != 0; i++) {
          mem[0x0025] = cmd[i];
          mem[0x0024] = cmd[i];
          key_irq_pending = true;
          for (int t = 0; t < 2000; t++) {
            uint64_t p = cpu.step();
            tickPeripherals(p);
          }
        }
        mem[0x0024] = 0;
      }
    }
    if (help_menu_active && vk == fabgl::VK_ESCAPE) {
      help_menu_active = false;
      return;
    }

    if (vk == fabgl::VK_F2 && down) {                                       //  "RUN" + Enter!
      // "RUN\r" in den KC-87 Tastaturpuffer schreiben:
      const char* run_cmd = "RUN\r";
      for (int i = 0; run_cmd[i] != 0; i++) {
        mem[0x0025] = run_cmd[i];
        mem[0x0024] = run_cmd[i];
        key_irq_pending = true;
        // Kurze CPU-Schleife ausführen, damit das OS jedes Zeichen abholt:
        for (int t = 0; t < 2000; t++) {
          uint64_t p = cpu.step();
          tickPeripherals(p);
        }
      }
      mem[0x0024] = 0;
    }

    if (vk == fabgl::VK_CAPSLOCK && down) {                                 // CapsLock-Taste
      kc_capslock_mode = !kc_capslock_mode;
    }

    if (vk == fabgl::VK_F4 && down) {                                       // F4 - Bin datei als h speichern

      //exportGrafpBinHeader();
    }

    if (vk == fabgl::VK_F3 && down) {                                      // Robotron Grafikerweiterung an / aus
      gfx_mode = (gfx_mode + 1) % 3;
      gfx_port_ctrl = 0x00;
      krt_port_b8   = 0x00;
      if (gfx_mode == 0) osd_text = " GRAFIKMODUL: AUS ";
      if (gfx_mode == 1) osd_text = " GRAF 256x192 (1) ";
      if (gfx_mode == 2) {
        osd_text = " KRT  320x192 (2) ";
        if (gfx_mode == 2) {
          memcpy_P(&mem[0x8D60], grafp_rom_bin, sizeof(grafp_rom_bin));
          mem[0x0036] = 0x00;
          mem[0x0037] = 0xC0;
        }
      }
      osd_until_ms = millis() + 1500;
    }

    if (vk == fabgl::VK_F4 && down) {
      if (megarom_psram != nullptr) {
        megarom_enabled = !megarom_enabled;
        osd_text = megarom_enabled ? "MEGAROM: EIN" : "MEGAROM: AUS";
      } else {
        osd_text = "KEIN MEGAROM IM PSRAM";
      }

      if (megarom_enabled) {
        megarom_hw_off = false;
        megarom_bank = 0;
      }
      osd_until_ms = millis() + 1500;
    }


    if (vk == fabgl::VK_F5 && down) {                                      // Turbomodus ein / aus (2,45MHz / 12,5MHz)
      turbo_mode = !turbo_mode;
      osd_text = turbo_mode ? "   TURBO: AN    " : "   TURBO: AUS   ";
      osd_until_ms = millis() + 1500;
    }

    if (vk == fabgl::VK_F6 && down) {                                      //Umschaltung 8/16 Farben
      color16_mode = !color16_mode;
      osd_text = color16_mode ? "   16 FARBEN    " : " 8 FARBEN+BLINK ";
      osd_until_ms = millis() + 1500;
    }

    // PrintScreen (Druck) speichert Screenshot als /KC87/SNAPxxx.BMP
    if (vk == fabgl::VK_PRINTSCREEN && down) {
      static char snap_osd[24];
      String s = saveKC87Screenshot();
      snprintf(snap_osd, sizeof(snap_osd), "%s", s.c_str());
      osd_text     = snap_osd;
      osd_until_ms = millis() + 1500;
      continue;
    }

    // F8 schaltet den KC-87 Grafikzeichen (ASCII + 128) ein und aus:
    if (vk == fabgl::VK_F8 && down) {
      kc_graphic_mode = !kc_graphic_mode;
      PS2Controller.keyboard()->setLEDs(false, false, kc_graphic_mode);  //LED bei Grafik einschalten
    }

    if (vk == fabgl::VK_F9 && down) {         // Speichermonitor öffnen
      openMemoryMonitor();
    }

    if (vk == fabgl::VK_F11 && down) {        //Basicprogramm speichern
      saveKC87BasicToSD();
    }

    if (vk == fabgl::VK_F12 && down) {        //Programm laden
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        zurueckZumStarter();
      } else {
        openSDFileMenu();
      }
    }
if (vk == fabgl::VK_F10 && down) {        // F10 Warmstart / Shift-F10 Hardreset
      sound_active = false;
      updateKC87Sound();

      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        // Shift + F10 = KALTSTART (gesamtes RAM & Bildschirmspeicher löschen)
        memset(mem, 0x00, 0xC000);
        memset(vram, 0x00, 0x0800);
      } else {
        // F10 = WARMSTART (nur OS-Systembereich 0x0000..0x02FF zurücksetzen, Programme bleiben erhalten!)
        memset(mem, 0x00, 0x0300);
      }

      // Reset-Sprung an 0x0000 -> 0xF000 immer sicherstellen
      mem[0] = 0xC3;
      mem[1] = 0x00;
      mem[2] = 0xF0;

      gfx_port_ctrl = 0x00;
      gfx_addr_low  = 0x00;
      krt_port_b8   = 0x00;
      memset(gfx_vram, 0, sizeof(gfx_vram));
      memset(krt_vram, 0, sizeof(krt_vram));
      color16_mode = false;

      // Grafik-ROMs & Mega-ROM-Modul sofort wieder einbinden!
      initKC87ROMsAndGfx(false);
      if (megarom_psram != nullptr) {
        megarom_enabled = true;
        megarom_hw_off  = false;
        megarom_bank    = 0;
      }

      cpu.reset();
    }
  }


  // 2. Kontinuierlicher Joystick-Status (Pfeiltasten + SPACE/ENTER -> JOYST(1) & Mega-ROM-MENU):
  if (kb && kb->isKeyboardAvailable()) {
    static bool prev_enter_down = false;
    bool enter_down = kb->isVKDown(fabgl::VK_RETURN) || kb->isVKDown(fabgl::VK_KP_ENTER);

    // Nur wenn ENTER schon VOR dem Start von MENU gehalten wurde, einmalig abfangen
    if (enter_down && !prev_enter_down && mem[0x0101] == 'M' && mem[0x0102] == 'E') {
      mem[0x0101] = 0; // Puffer-Marker einmalig löschen, damit alle weiteren ENTER im MENU gehen!
      wait_enter_release = true;
    }
    if (!enter_down) {
      wait_enter_release = false;
    }
    prev_enter_down = enter_down;

    bool fire_down = kb->isVKDown(fabgl::VK_SPACE) || kb->isVKDown(fabgl::VK_LCTRL) || kb->isVKDown(fabgl::VK_RCTRL) ||
                     (enter_down && !wait_enter_release);

    uint8_t joy_e = 0;
    if (kb->isVKDown(fabgl::VK_LEFT))  joy_e |= 0x01; // Bit 0: Links
    if (kb->isVKDown(fabgl::VK_RIGHT)) joy_e |= 0x02; // Bit 1: Rechts
    if (kb->isVKDown(fabgl::VK_DOWN))  joy_e |= 0x04; // Bit 2: Runter
    if (kb->isVKDown(fabgl::VK_UP))    joy_e |= 0x08; // Bit 3: Hoch
    if (fire_down)                     joy_e |= 0x30; // Bit 4+5: Feuerknopf / Menü-Auswahl (SPACE / ENTER)

    kc87_joy_e  = joy_e;
    mem[0x006B] = joy_e;
  }
  /*
  if (kb && kb->isKeyboardAvailable()) {
    static bool prev_enter_down = false;
    bool enter_down = kb->isVKDown(fabgl::VK_RETURN) || kb->isVKDown(fabgl::VK_KP_ENTER);
    if (enter_down && mem[0x0101] == 'M' && mem[0x0102] == 'E') {
      wait_enter_release = true; // ENTER vom Starten des Befehls "MENU" erst loslassen lassen
    }
    if (!enter_down) {
      wait_enter_release = false;
    }

    uint8_t joy_e = 0;
    if (kb->isVKDown(fabgl::VK_LEFT))  joy_e |= 0x01; // Links
    if (kb->isVKDown(fabgl::VK_RIGHT)) joy_e |= 0x02; // Rechts
    if (kb->isVKDown(fabgl::VK_UP))    joy_e |= 0x08; // Hoch
    if (kb->isVKDown(fabgl::VK_DOWN))  joy_e |= 0x04; // Runter
    if (enter_down)                    joy_e |= 0x30; // Feuerknopf / Klick
    kc87_joy_e = joy_e;
    prev_enter_down = enter_down;

  }
*/
  static uint32_t last_us = micros();
  static int cycle_debt = 0;

  uint32_t now_us = micros();
  if ((uint32_t)(now_us - last_us) >= 20000) {
    // Exakte, drift-freie 50-Hz-Taktung (100,0% Originalgeschwindigkeit)
    last_us += 20000;
    if ((uint32_t)(now_us - last_us) > 60000) {
      last_us = now_us;
    }


    // Im 50-Hz-Takt in loop():
    if (mem[0x006A] > 0 && sound_active) {
      os_beep_running = true;
      mem[0x006A] = 0;
    } else if (os_beep_running) {
      os_beep_running = false;
      sound_active = false;
      updateKC87Sound();
    }

    if (sound_active && mem[0x006A] == 0 && (millis() - last_ctc0_ms > 60)) {
      sound_active = false;
      updateKC87Sound();
    }
    // Tastaturmatrix & Peripherie pro 20-ms-Frame aktualisieren
    kbd_update(&kbd, 20000);
    tickPeripherals(0);

    // Originaltakt: 49.152 Z80-Takte pro 20 ms (= 2,4576 MHz)
    // Turbomodus:  110.000 Z80-Takte pro 20 ms (~2x schneller, ca. 5 MHz)
    int target_cycles = turbo_mode ? 110000 : 49152;
    int cycles = cycle_debt;
    while (cycles < target_cycles) {
      cycles += cpu.step();

      // Tastatur-Interrupt (Vektor 0x06 -> [0206]=FCC2) genau einmal pro Tastendruck auslösen
      if (cpu.getIFF1() && key_irq_pending) {
        cpu.IRQ(0x06);
        key_irq_pending = false;
      }
    }
    cycle_debt = cycles - target_cycles;

    //---------------- Geschwindigeit messen -------------------------------------------
    /*
      static uint64_t total_tstates = 0;
      static uint32_t last_perf_ms  = 0;
      total_tstates += (cycles - cycle_debt); // die in diesem Frame ausgeführten T-States

      uint32_t now_perf_ms = millis();
      if (now_perf_ms - last_perf_ms >= 2000) {
      float mhz = (float)total_tstates / ((now_perf_ms - last_perf_ms) * 1000.0f);
      Serial.printf("KC-87 Takt: %.4f MHz (Soll: 2.4576 MHz -> %.1f%%)\n",
                    mhz, (mhz / 2.4576f) * 100.0f);
      total_tstates = 0;
      last_perf_ms  = now_perf_ms;
      }*/
    //---------------- Geschwindigeit messen -------------------------------------------

    renderKC87Screen();

    // KC-87 Echtzeituhr (0x001D = Stunden, 0x001E = Minuten, 0x001F = Sekunden) quarzgenau im 1-Sekunden-Takt führen
    static uint32_t last_rtc_us = 0;
    uint32_t now_rtc = micros();
    if ((uint32_t)(now_rtc - last_rtc_us) >= 1000000UL) {
      last_rtc_us += 1000000UL;
      uint8_t sec = mem[0x001F] + 1;
      if (sec >= 60) {
        sec = 0;
        uint8_t min = mem[0x001E] + 1;
        if (min >= 60) {
          min = 0;
          uint8_t std = mem[0x001D] + 1;
          if (std >= 24) std = 0;
          mem[0x001D] = std;
        }
        mem[0x001E] = min;
      }
      mem[0x001F] = sec;
    }
  }
}
//########################################################## App-Starter laden #####################################################################################################
void zurueckZumStarter() {

  //  otadata-Partition suchen
  const esp_partition_t *find_partition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL
                                          );

  if (find_partition != NULL) {
    esp_partition_erase_range(find_partition, 0, find_partition->size);
  }
  // Hardware-Neustart
  delay(500);
  esp_restart();
}
