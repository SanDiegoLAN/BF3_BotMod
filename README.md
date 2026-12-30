# Battl3Bots

AI bots for **Battlefield 3 dedicated servers** (`bf3_server_Final.exe`, offline / LAN). Formerly "BF3 BotMod".

The bots fill your server and play the mode on their own. They take objectives, drive and fly vehicles, and revive, heal and resupply each other. They also answer your in-game commands ("Get in", "Need medic", "Need ammo", "Get out").

---

Supported maps:

All of the base game maps as well as the maps from DLC 1, DLC 3, and DLC 5.

Supported modes:

- Conquest (all variations)
- Rush (Damavand Peak and Seine Crossing are not supported for Rush)
- Capture the Flag
- Air Superiority
- Tank Superiority

---

## Install

1. Download `Battl3Bots-beta.zip` from the [latest release](../../releases/latest).
2. Unzip it.
3. Run `BF3-BotMod-beta\Install-BotMod.bat` and pick your server's `bf3_server_Final.exe`.
4. Start the server as usual (ALP, bf4play, BF-Portable or a .bat). A **Battl3Bots** console window opens with it.

Full instructions, settings and admin commands are in [`BF3-BotMod-beta/README.txt`](BF3-BotMod-beta/README.txt).

Note: the per-map navigation data (over 100 MB) ships only in the release zip, not in this repository.

---

## Internal names

The files keep their old internal names (`BotModCore.dll`, the `BotMod` folder, `BotMod_*.txt`), so existing installs and settings carry over when you update.

---

## Building from Source (Arch Linux and MinGW-w64)

### 1. Install Dependency
```bash
sudo pacman -S mingw-w64-gcc
```

### 2. Compile `BotModCore.dll`
```bash
mkdir out
i686-w64-mingw32-gcc -O1 -mstackrealign -mno-sse -mno-sse2 -fno-strict-aliasing -fno-omit-frame-pointer -Wall -shared -static-libgcc -o out/BotModCore.dll src/core.c src/nav.c src/chat.c -lws2_32
```
