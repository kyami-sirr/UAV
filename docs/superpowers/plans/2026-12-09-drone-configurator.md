# Drone Configurator (fork INAV Configurator) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fork INAV Configurator into a Linux-only personal app that also flashes DroneBridge onto an ESP32, connects to the FC over DroneBridge WiFi in one click, and runs a wizard that links ESP32 ↔ FC.

**Architecture:** Fork of upstream `iNavFlight/inav-configurator` (Electron + Vite + jQuery, ES modules). New features live in new files (`js/esp32/*`, `tabs/esp32_*`) and touch upstream files only for registration, so the fork can keep merging upstream. Pure logic (firmware layout, error explanations, wizard settings) sits in small modules with `node:test` tests. Hardware I/O (esptool-js, MSP, HTTP) stays thin around them.

**Tech Stack:** Electron, Vite, electron-forge, jQuery, i18next, `fflate` (already a dependency), `esptool-js` (new), `node:test`.

**Spec:** `docs/superpowers/specs/2026-12-09-drone-configurator-design.md`

## Global Constraints

- Linux only, personal use. No signing, no auto-update, no Windows/macOS work.
- License stays GPL-3.0. Product name in UI: keep "INAV Configurator" until the theme phase (e) renames it.
- Firmware: official INAV targets only. The STM32 flasher (`tabs/firmware_flasher.*`) is not modified.
- DroneBridge facts (verified in v2.4.1 source and release zip):
  - AP IP `192.168.2.1`, TCP port `5760`, default SSID `DroneBridge for ESP32`, default password `dronebridge`.
  - Settings API: `GET /api/settings` and `POST /api/settings`. The JSON keys include `gpio_tx`, `gpio_rx`, `baud`, `proto`, `ssid`, `wifi_pass`. A POST saves to NVS and **reboots the ESP32 after about 2 s**.
  - `proto` values: `1` = MSP/LTM, `4` = MAVLink (the default), `5` = transparent. The wizard uses `5`.
  - Release asset `DroneBridge_ESP32_v*_stable.zip` holds `DroneBridge_ESP32_v*_stable/<variant>/{bootloader.bin, partition-table.bin, db_esp32.bin, www.bin, flash_args.txt}`.
    Generic variants: `esp32`, `esp32s2`, `esp32s3`, `esp32c3`, `esp32c6`.
  - `flash_args.txt` lists paths with subfolders (`bootloader/bootloader.bin`), but the zip is flat. Match by basename.
    Bootloader offset is `0x1000` on esp32/esp32s2 and `0x0` on the others. Read it from the file, don't hardcode it.
- DFU permission on Linux (STM32): rely on the upstream flasher's existing DFU error message plus INAV's documented udev rule. We don't touch the STM32 flasher, so this conflict in the spec is resolved toward "not modified".
- Link baud: **115200** on both sides (INAV MSP baud and DroneBridge `baud`).
- New UI strings go in `locale/en/messages.json` (English) and a new `locale/id/messages.json` (Indonesian). Add `'id'` to `availableLanguages` in `js/localization.js`.
- Repo: `configurator/` inside the project folder. It is a git clone of upstream with remote `upstream`, and work happens on branch `main-custom`. Every commit message ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.

## Review Focus

1. **ESP32 unplugged or flash fails halfway.** Expected: a clear error, the Flash button works again, and a hint to retry with "Hapus total". Pinned in Task 4 (`explainFlashError` tests) and the Task 4 manual check.
2. **No internet when flashing.** Expected: a message asking to check the internet connection, not a hang. Pinned in Task 3 (`fetchLatestRelease` rejects with `OFFLINE`).
3. **The PC isn't on the DroneBridge WiFi when the wizard saves.** Expected: a timeout message within 5 s that names the WiFi to join. Pinned in Task 6 (`postDroneBridgeSettings` timeout test).
4. **The chosen FC UART is already used (GPS, serial RX, …).** Expected: the wizard refuses and says which function is on it. Pinned in Task 6 (`enableMspOnPort` test).
5. **Serial permission denied on Linux.** Expected: the message shows `sudo usermod -aG dialout $USER` and says to log out and back in. Pinned in Task 4 (`explainFlashError` test).

---

### Task 1: Fork builds and runs on Linux

**Files:**
- Create: `configurator/` (clone)

- [ ] **Step 1:** `git clone https://github.com/iNavFlight/inav-configurator.git configurator && cd configurator && git remote rename origin upstream && git checkout -b main-custom`
- [ ] **Step 2:** `yarn install`. Expected: exits 0.
- [ ] **Step 3:** `yarn test`. Expected: all tests pass. Record the count as the baseline.
- [ ] **Step 4:** `yarn start`. Expected: the window opens and the Firmware Flasher tab loads. Close it.
- [ ] **Step 5:** No commit needed (nothing changed).

---

### Task 2: DroneBridge firmware layout (pure logic)

**Files:**
- Create: `configurator/js/esp32/dronebridgeFirmware.js`
- Test: `configurator/tests/dronebridge-firmware.test.mjs`

**Interfaces:**
- Produces:
  - `parseFlashArgs(text: string) -> Array<{address: number, file: string}>`. `file` is the basename.
  - `chipToVariant(chipName: string) -> string`. Maps esptool-js names to variants: `'ESP32'→'esp32'`, `'ESP32-S2'→'esp32s2'`, `'ESP32-S3'→'esp32s3'`, `'ESP32-C3'→'esp32c3'`, `'ESP32-C6'→'esp32c6'`. Any other name throws `Error('UNSUPPORTED_CHIP:<name>')`.
  - `buildFlashPlan(zipFiles: Record<string, Uint8Array>, chipName: string, mode: 'update'|'full') -> {eraseAll: boolean, images: Array<{address:number, name:string, data:Uint8Array}>}`.
    `zipFiles` is the output of `fflate.unzipSync`. Find `<anything>/<variant>/flash_args.txt`.
    In `update` mode, include only `db_esp32.bin` and `www.bin` and set `eraseAll=false`, which keeps NVS settings.
    In `full` mode, include every image in flash_args and set `eraseAll=true`.
    A file that is missing from the zip throws `Error('MISSING_FILE:<name>')`.

- [ ] **Step 1: Write failing tests**

```js
// flash_args fixture copied from the real esp32 variant
const ESP32_ARGS = `--flash_mode dio --flash_freq 40m --flash_size 2MB
0x1000 bootloader/bootloader.bin
0x10000 db_esp32.bin
0x8000 partition_table/partition-table.bin
0x190000 www.bin`;

test('parseFlashArgs reads offsets and basenames', () => {
  assert.deepEqual(parseFlashArgs(ESP32_ARGS), [
    {address: 0x1000, file: 'bootloader.bin'}, {address: 0x10000, file: 'db_esp32.bin'},
    {address: 0x8000, file: 'partition-table.bin'}, {address: 0x190000, file: 'www.bin'}]);
});
test('chipToVariant maps S3 and rejects ESP8266', () => {
  assert.equal(chipToVariant('ESP32-S3'), 'esp32s3');
  assert.throws(() => chipToVariant('ESP8266'), /UNSUPPORTED_CHIP:ESP8266/);
});
test('update plan keeps bootloader/partitions and does not erase', () => {
  const p = buildFlashPlan(fakeZip('esp32', ESP32_ARGS), 'ESP32', 'update');
  assert.equal(p.eraseAll, false);
  assert.deepEqual(p.images.map(i => [i.address, i.name]), [[0x10000,'db_esp32.bin'],[0x190000,'www.bin']]);
});
test('full plan writes all four images and erases', () => {
  const p = buildFlashPlan(fakeZip('esp32', ESP32_ARGS), 'ESP32', 'full');
  assert.equal(p.eraseAll, true);
  assert.equal(p.images.length, 4);
  assert.equal(p.images.find(i => i.name === 'bootloader.bin').address, 0x1000);
});
test('missing image throws MISSING_FILE', () => {
  const z = fakeZip('esp32', ESP32_ARGS); delete z['DroneBridge_ESP32_v2_4_1_stable/esp32/www.bin'];
  assert.throws(() => buildFlashPlan(z, 'ESP32', 'update'), /MISSING_FILE:www.bin/);
});
```
`fakeZip(variant, args)` is a helper in the test file. It returns `{'DroneBridge_ESP32_v2_4_1_stable/<variant>/flash_args.txt': utf8(args), …/<each bin>: new Uint8Array([1])}`.

- [ ] **Step 2:** `node --test tests/dronebridge-firmware.test.mjs`. Expected: FAIL (module not found).
- [ ] **Step 3:** Implement the three functions in `js/esp32/dronebridgeFirmware.js` as ES module named exports. Pure functions, no DOM or Electron.
- [ ] **Step 4:** Run again. Expected: PASS. Run `yarn test`. Expected: baseline count + 5, all pass.
- [ ] **Step 5:** Commit `feat(esp32): DroneBridge firmware layout parser`.

---

### Task 3: Firmware source (online latest only)

**Files:**
- Create: `configurator/js/esp32/dronebridgeRelease.js`
- Test: `configurator/tests/dronebridge-release.test.mjs`

**Interfaces:**
- Produces:
  - `pickStableAsset(releaseJson) -> {name: string, url: string}`. Takes the asset whose name matches `/_stable\.zip$/` and uses its `browser_download_url`. If there is none, throws `Error('NO_STABLE_ASSET')`.
  - `async fetchLatestRelease(fetchFn = fetch) -> {tag: string, name: string, zip: Uint8Array}`. GETs `https://api.github.com/repos/DroneBridge/ESP32/releases/latest`, then downloads the asset.
    A network failure (fetch throws `TypeError`) rejects with `Error('OFFLINE')`. A non-200 response rejects with `Error('HTTP_<status>')`.
  - (Owner decision 2026-12-09: online only, no local-zip option.)

- [ ] **Step 1: Failing tests** with an injected `fetchFn`:
  - `pickStableAsset` picks `DroneBridge_ESP32_v2_4_1_stable.zip` from a list that also has `source.zip`.
  - `pickStableAsset` throws `NO_STABLE_ASSET` when the list is empty.
  - `fetchLatestRelease(() => { throw new TypeError('fetch failed') })` rejects `/OFFLINE/`.
  - A fetchFn that returns `{ok:false,status:403}` rejects `/HTTP_403/`.
  - Happy path returns `tag:'v2.4.1'` and `zip` equal to the bytes served.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Run. Expected: PASS. `yarn test` all green.
- [ ] **Step 5:** Commit `feat(esp32): fetch DroneBridge release or local zip`.

---

### Task 4: ESP32 flasher tab

**Files:**
- Create: `configurator/js/esp32/esp32Flasher.js`, `configurator/js/esp32/flashErrors.js`, `configurator/tabs/esp32_flasher.html`, `configurator/tabs/esp32_flasher.js`, `configurator/src/css/tabs/esp32_flasher.css`, `configurator/locale/id/messages.json`
- Modify: `configurator/js/main/main.js` (Web Serial handlers), `configurator/js/gui.js` (`defaultAllowedTabsWhenDisconnected` += `'esp32_flasher'`), `configurator/js/configurator_main.js` (import + `case 'esp32_flasher'`), `configurator/index.html` (`<li class="tab_esp32_flasher">` in `ul.mode-disconnected`, after `tab_firmware_flasher`), `configurator/js/localization.js` (`'id'`), `configurator/locale/en/messages.json`, `configurator/package.json` (`esptool-js`)
- Test: `configurator/tests/esp32-flash-errors.test.mjs`

**Interfaces:**
- Consumes: `buildFlashPlan`, `chipToVariant` (Task 2); `fetchLatestRelease` (Task 3).
- Produces:
  - `explainFlashError(err: Error|string) -> {key: string, detail?: string}`. Returns an i18n key, mapped by matching the message:
    - `/Permission denied|EACCES/` → `esp32ErrDialout` (text includes `sudo usermod -aG dialout $USER` and says to log out and back in)
    - `/Failed to connect|Timed out waiting for packet header|No serial data received/` → `esp32ErrHoldBoot`
    - `/OFFLINE/` → `esp32ErrOffline` (asks to check the internet connection)
    - `/UNSUPPORTED_CHIP:(.+)/` → `esp32ErrChip` with `detail` = the chip name
    - `/MISSING_FILE|NO_STABLE_ASSET/` → `esp32ErrBadZip`
    - `/device has been lost|disconnected|NetworkError/` → `esp32ErrUnplugged` (suggests retrying with "Hapus total")
    - otherwise → `esp32ErrUnknown` with `detail` = the raw message
  - `async flashEsp32({portPath: string, zip: Uint8Array, mode: 'update'|'full', onProgress(pct:number), onLog(line:string)}) -> {chip: string}`.

- [ ] **Step 1: Failing tests** for `explainFlashError`: one per mapping row above (7 tests), using real-looking messages, e.g. `'Error: Permission denied, cannot open /dev/ttyUSB0'` → `esp32ErrDialout`.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3:** Implement `flashErrors.js`. Run. Expected: PASS.
- [ ] **Step 4: Web Serial in Electron.** Do this in `js/main/main.js`:
  - Add an IPC `esp32:setTargetPort(path)` that stores the path.
  - Handle `session.on('select-serial-port', (e, portList, wc, cb) => { e.preventDefault(); cb(matchPortId(portList, storedPath)) })`. `matchPortId` compares `portList[i].portName` against the basename of the path (`/dev/ttyUSB0` → `ttyUSB0`) and returns `''` if nothing matches.
  - Extend `setPermissionCheckHandler`/`setDevicePermissionHandler` to also allow `'serial'`.
  - Expose `esp32SetTargetPort` in `preload.js`.
- [ ] **Step 5:** `yarn add esptool-js`, then implement `flashEsp32`:
  - Set the target port, call `navigator.serial.requestPort()`, then `new Transport(port)` and `new ESPLoader({transport, baudrate: 460800, terminal})`.
  - `chip = await loader.main()`, then `plan = buildFlashPlan(unzipSync(zip), loader.chip.CHIP_NAME, mode)`.
  - `loader.writeFlash({fileArray: plan.images, flashSize: 'keep', eraseAll: plan.eraseAll, compress: true, reportProgress})`, then `loader.after('hard_reset')`.
  - Always `transport.disconnect()` in `finally`.
  - Match the data format to what the installed esptool-js version accepts (Uint8Array or binary string). Check its typings.
- [ ] **Step 6: The tab.** Follow the pattern of `tabs/sitl.js` (`initialize(callback)`, `cleanup(callback)`, `GUI.load(...)`). It contains:
  - A port dropdown filled from `window.electronAPI.listSerialDevices()`, with a Refresh button.
  - The firmware source is always the latest online release. Show its tag once downloaded.
  - A mode choice: "Update (setting tetap)" (default) or "Hapus total". When "Hapus total" is picked, show a warning: `esp32WarnFullErase`.
  - A Flash button, a progress bar, and a log area.
  - While flashing, disable the button and make `cleanup` refuse to leave the tab (`GUI.tab_switch_in_progress` pattern / confirm dialog).
  - On error, show `i18n.getMessage(explainFlashError(e).key)` plus the detail, then re-enable the button.
- [ ] **Step 7:** Add every `esp32*` key to `locale/en/messages.json` (English) and `locale/id/messages.json` (Indonesian). Add `'id'` to `availableLanguages`.
- [ ] **Step 8:** `yarn test`. Expected: all pass. `yarn start`. Expected: the "ESP32 Flasher" tab shows while disconnected.
- [ ] **Step 9: Manual hardware check** with an ESP32 DevKit on `/dev/ttyUSB0`:
  - (a) Full mode succeeds, and the `DroneBridge for ESP32` WiFi appears.
  - (b) Change the SSID through the web UI, then flash in update mode. The SSID is still the one you set.
  - (c) Unplug mid-flash. You get the unplugged message and the button is usable again.
  - (d) A user without `dialout` sees the dialout message.
- [ ] **Step 10:** Commit `feat(esp32): ESP32/DroneBridge flasher tab`.

---

### Task 5: One-click "DroneBridge (WiFi)" connection

**Files:**
- Modify: `configurator/js/port_handler.js` (near line 206, after the TCP option), `configurator/js/serial_backend.js` (around lines 106–116 where `#port-override` is shown, and line 195 where `tcp` connects)
- Create: `configurator/js/esp32/dronebridgeDefaults.js`

**Interfaces:**
- Produces: `DRONEBRIDGE_ADDR = '192.168.2.1:5760'` and `DRONEBRIDGE_WIFI = {ssid: 'DroneBridge for ESP32', pass: 'dronebridge'}` from `dronebridgeDefaults.js`.

- [ ] **Step 1:** Add an option `{value: 'tcp', text: 'DroneBridge (WiFi)', data: {isTcp: true, isDroneBridge: true}}`.
  When it is selected and `#port-override` is empty, fill it with `DRONEBRIDGE_ADDR`. The connect path stays the existing TCP one.
- [ ] **Step 2:** `yarn test`. Expected: all pass.
- [ ] **Step 3: Manual check:** with the PC on the DroneBridge WiFi and the ESP32 wired to the FC (after Task 6, or set up by hand), pick "DroneBridge (WiFi)" and click Connect. The Setup tab shows the FC attitude.
- [ ] **Step 4:** Commit `feat: DroneBridge WiFi connect preset`.

---

### Task 6: Wizard "Sambungkan ESP32 ↔ FC"

**Files:**
- Create: `configurator/js/esp32/linkWizard.js`, `configurator/tabs/esp32_link.html`, `configurator/tabs/esp32_link.js`, `configurator/src/css/tabs/esp32_link.css`
- Modify: `configurator/js/gui.js` (`defaultAllowedTabsWhenConnected` += `'esp32_link'`), `configurator/js/configurator_main.js`, `configurator/index.html` (`ul.mode-connected`), both locale files
- Test: `configurator/tests/esp32-link-wizard.test.mjs`

**Interfaces:**
- Consumes: `mspHelper.loadSerialPorts`/`saveSerialPorts`, `FC.SERIAL_CONFIG.ports` (`{identifier, functions: string[], msp_baudrate, …}`), and the save-and-reboot pattern in `tabs/ports.js:289-305` (`MSP_EEPROM_WRITE` then `MSP_SET_REBOOT`); `DRONEBRIDGE_*` (Task 5).
- Produces:
  - `enableMspOnPort(ports, identifier: number, baud = '115200') -> ports`. Returns a new array and does not mutate the input. Adds `'MSP'` to that port's functions and sets `msp_baudrate`.
    It throws `Error('PORT_BUSY:<fn>')` if the port already has any function other than `MSP`. It throws `Error('NO_PORT')` if the identifier is not in the array.
    VCP (identifier 20) is never offered in the UI.
  - `buildDroneBridgeSettings({gpioTx, gpioRx, ssid, pass}) -> {gpio_tx, gpio_rx, baud: 115200, proto: 5, ssid?, wifi_pass?}`.
    GPIOs must be integers 0–48 and different from each other, otherwise it throws `Error('BAD_GPIO')`.
    `pass`, when given, must be 8–64 characters, otherwise it throws `Error('BAD_PASS')`.
    An empty ssid or pass is omitted, which keeps the current value.
  - `async postDroneBridgeSettings(settings, requestFn, timeoutMs = 5000)`. POSTs JSON to `http://192.168.2.1/api/settings` with renderer `fetch` (the main window has `webSecurity: false`, so CORS does not apply).
    A timeout or network error rejects with `Error('DB_UNREACHABLE')`. A non-200 response rejects with `Error('DB_HTTP_<status>')`.

- [ ] **Step 1: Failing tests:**
  - `enableMspOnPort` adds MSP and baud `'115200'` to UART2, and the original array is unchanged.
  - A port with `['GPS']` throws `/PORT_BUSY:GPS/`.
  - An unknown id throws `/NO_PORT/`.
  - `buildDroneBridgeSettings({gpioTx:17,gpioRx:16})` deep-equals `{gpio_tx:17,gpio_rx:16,baud:115200,proto:5}`.
  - tx === rx throws `/BAD_GPIO/`, and gpio 49 throws `/BAD_GPIO/`.
  - pass `'1234567'` throws `/BAD_PASS/`.
  - A `postDroneBridgeSettings` whose requestFn never resolves rejects `/DB_UNREACHABLE/` with `timeoutMs: 50`.
  - A 500 response rejects `/DB_HTTP_500/`.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3:** Implement `linkWizard.js` (pure plus the injected requestFn). Run. Expected: PASS.
- [ ] **Step 4:** (dropped — renderer `fetch` works because `webSecurity: false`; see ledger ruling.)
- [ ] **Step 5: Wizard tab** (connected mode, FC on USB). The steps in order:
  1. Pick an FC UART from `FC.SERIAL_CONFIG.ports` (VCP excluded, shown as `UARTn`, and busy ports marked).
  2. Enter the ESP32 TX/RX GPIO numbers, plus an optional new WiFi name and password.
  3. Show the reminder: "Hubungkan WiFi PC ke `DroneBridge for ESP32`".
  4. On "Terapkan", first run `postDroneBridgeSettings`, because it fails fast if the PC isn't on that WiFi. Then run `enableMspOnPort` → `saveSerialPorts` → EEPROM write → reboot (same as `tabs/ports.js`).
  5. The final screen says: "Cabut USB, pilih DroneBridge (WiFi), klik Connect". It has a button that selects the Task 5 preset in the port picker.
  - Every error maps to an i18n key that explains it (`DB_UNREACHABLE` → join WiFi `DroneBridge for ESP32`, password `dronebridge`, `PORT_BUSY` → the function name, etc.).
- [ ] **Step 6:** `yarn test`. Expected: all pass.
- [ ] **Step 7: Manual hardware check:** run the wizard against a real FC (official INAV) and an ESP32 from Task 4. After the reboot, Task 5 Connect over WiFi works and the Setup tab shows live attitude.
  - Also check: picking the GPS UART is refused, and running it with the PC on the home WiFi shows the unreachable message.
- [ ] **Step 8:** Commit `feat(esp32): ESP32↔FC link wizard`.

---

### After this plan

Phase (e), the theme and rename, needs mockups approved by the owner first. It gets its own spec and plan. Nothing in Tasks 1–6 depends on it.
