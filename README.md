# Project de Lucien ESP32

Firmware ESP-IDF for the Quandong ESP32-S3 board already configured in this
repository. It displays nearby Wi-Fi and Bluetooth signal levels on the built-in
320 x 240 ILI9341 display.

## Hardware

- Quandong ESP32-S3 2.8-inch development board
- SPI ILI9341 display
- ESP32-S3 BLE 5 controller
- Built-in ES8311 audio codec and speaker

The ESP32-S3 does not provide Bluetooth Classic (BR/EDR), so the Bluetooth
status is implemented with connectable BLE advertising and a short periodic
active scan for nearby BLE devices. Advertising pauses during the scan. Device
names are shown only when included in advertisements or scan responses; other
devices appear as "Sans nom" with part of their address. Bluetooth Classic
and devices that are not advertising are not detected.

## Controls

The lists page shows Wi-Fi networks and Bluetooth devices side by side, up to
32 of each in groups of ten. Networks are ordered by signal strength and have
an RSSI reading in dBm and a small signal bar. Long names are shortened to fit.
The Wi-Fi heading shows the current list group and total number of groups.
Press BOOT to move through the list groups, the Wi-Fi and Bluetooth graphs,
weather, forecast, satellite, and Internet radio, then back to the lists.
Each graph and gauge show a combined signal score: every detected
network or BLE device contributes according to its RSSI, from zero at -100 dBm
or weaker to full weight at -30 dBm or stronger. The score is a percentage of
32 full-strength signals, not a dBm reading or a measure of network traffic.
Only the stored scan results are counted; a failed Wi-Fi scan is shown as an
error and plotted as zero. Pressing BOOT normally plays a short two-tone retro
confirmation sound through the speaker; the sound is skipped while the radio uses it.
After the graphs, BOOT displays the current weather in Montpellier,
the seven-day forecast, the animated Meteosat view and L'Eko des Garrigues radio.
The radio streams over HTTPS and stops when leaving its page; it retries after
connection errors. Radio volume is set to 75%, without changing the button beep.
Audio fades in over 250 ms when playback starts or resumes after buffering,
to reduce clicks from an abrupt start of the decoded audio.
The radio buffers 80,000 bytes of MP3 in PSRAM (about five seconds at 128 kbit/s)
before playback and refills if the buffer runs out, adding a short delay to the
live broadcast.
Its sound meter shows the decoded audio level, not whether
the speaker itself is working. The satellite page downloads up to eight frames and uses visible RGB
imagery by day and infrared imagery at night.
The satellite page shows real Meteosat imagery over Europe, not the animated
wind visualization from earth.nullschool.net.

The combined signal score is not radio power or network traffic. It includes
only the stored scan results, at most 32 Wi-Fi networks and 32 BLE devices.
Scans pause while Wi-Fi connects or the radio page is open; BLE advertising pauses during BLE scans.
The weather page shows a Wi-Fi error code if a connection attempt fails.
The device connects to the configured Wi-Fi network only while a weather,
forecast, satellite, or radio page is open, and disconnects when returning to the
lists. Weather and satellite downloads start only on their respective pages;
an in-progress request may finish or fail after leaving the page.

## Build

Open this directory as the ESP-IDF workspace, set the target to `esp32s3`, then
open the ESP-IDF SDK Configuration Editor. Under **Partition Table**, select
**Custom partition table CSV** with filename `partitions.csv`; save before
building. The custom table retains the original NVS and PHY offsets and expands
the factory app partition to 4 MiB. Flash the partition table together with the
firmware when migrating. The project expects 16 MiB flash.

In **Component config > mbedTLS > Core Configuration > Memory allocation strategy**, select
**External SPIRAM**. This leaves enough internal RAM for HTTPS alongside BLE and
the display. TLS data in external RAM has less physical protection unless
PSRAM encryption is enabled.
Hardware AES acceleration is disabled in the firmware defaults to avoid
exhausting internal DMA memory during radio playback. HTTPS certificate
verification remains enabled.

In the SDK Configuration Editor, enter the SSID and password under
**Lucien - connexion meteo**. These values are stored in the local generated
configuration and embedded in the firmware; do not share either. The weather
uses Open-Meteo and the satellite uses EUMETSAT over HTTPS, so both need a
working Internet connection. The clock synchronizes using NTP after connecting;
the weather waits for a valid clock before downloading over HTTPS.

The BLE device is advertised as `Lucien ESP32`.
