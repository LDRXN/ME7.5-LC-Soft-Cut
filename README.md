<h1 align="center">🚀 Bosch ME7.5 LC Soft Cut</h1>

<p align="center">
  <strong>Fixed-Target Launch Control with Two-Stage Ignition Retard and OEM Output-Disable Cut</strong>
</p>

<p align="center">
  Bosch ME7.5 1MB • Manual / DSG Brake Activation • FLASH Calibration • Automatic XDF • ME7Sum
</p>

<p align="center">
  <a href="https://github.com/LDRXN/ME7.5-LC-Soft-Cut"><img src="https://img.shields.io/badge/GITHUB-LDRXN-181717?style=for-the-badge&amp;logo=github" alt="GitHub"></a>
  <a href="https://github.com/LDRXN/ME7.5-LC-Soft-Cut"><img src="https://img.shields.io/badge/BOSCH-ME7.5-red?style=for-the-badge" alt="Bosch ME7.5"></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/PYTHON-3.10%2B-3776AB?style=for-the-badge&amp;logo=python&amp;logoColor=white" alt="Python"></a>
  <img src="https://img.shields.io/badge/VERSION-V4.2-0078D4?style=for-the-badge" alt="Version">
  <img src="https://img.shields.io/badge/STATUS-BENCH-orange?style=for-the-badge" alt="Status">
</p>

---

## 🖥️ Linux & Windows Versions

The same Python console application supports both operating systems:

- 🐧 **Linux:** Python 3.10+; native `me7sum` or Wine for `me7sum.exe`.
- 🪟 **Windows:** Python 3.10+; native `me7sum.exe`, no Wine required.

```text
LDRXN_Launch_Control_V4_2.py
```

The patcher uses the Python standard library only. No PySide6, GUI or virtual environment is required.

> **Build:** `0.4.2-bench-xdf8-console`. This is an experimental bench build, not a vehicle-validated release.

---

## 📖 About

A Python console utility for installing fixed-target **Launch Control** on supported four-cylinder **Bosch ME7.5 1MB** firmware.

Unlike a timed hard-cut implementation, this version combines two calibrated ignition-retard windows with an existing Bosch output-disable command path. The launch target and calibration parameters are stored in FLASH rather than a mutable target RAM variable.

The application validates the matching ECU definition, detects supported hook structures, installs the LC runtime, creates a matching TunerPro XDF and optionally corrects checksums using ME7Sum.

The original BIN is never overwritten.

---

## ✨ Features

- ✅ Fixed Launch Control RPM stored in FLASH
- ✅ Two independent ignition-retard windows
- ✅ OEM output-disable command overlay at the upper RPM threshold
- ✅ Selectable clutch or brake activation
- ✅ Vehicle speed, accelerator and coolant temperature activation gates
- ✅ Dynamic detection of ignition, cut and `B_kr` hooks
- ✅ BIN / ECU identity validation
- ✅ Automatic free-code-area detection
- ✅ Existing V4 LC detection and calibration-only reconfiguration
- ✅ Controlled migration of supported V3 installations
- ✅ Automatic TunerPro XDF generation (8 editable parameters)
- ✅ Optional automatic ME7Sum checksum correction
- ✅ JSON and text technical reports
- ✅ Dry-run mode with no output files
- ✅ Linux and Windows console support

---

## 🦶 Launch Control Activation

The activation input is selected in the patcher:

| Mode | ECU signal | Activation |
|:---|:---|:---|
| Manual | `B_kuppl` | Clutch pressed |
| DSG / automatic use case | `B_br` | Brake pressed |

All activation conditions must be satisfied simultaneously:

```text
Selected pedal switch active
             +
Vehicle speed below threshold
             +
Accelerator at or above threshold
             +
Coolant at or above minimum temperature
             │
             ▼
      LC logic enabled
```

The brake option selects an ECU input only. It is not a DSG software conversion or a transmission CAN integration, and does not check gear, selector position or launch authorization from the transmission.

---

## 🎛️ Launch Control Configuration

| Parameter | Default |
|:---|---:|
| Launch RPM | 3500 RPM |
| Speed Threshold | 3.75 km/h |
| Accelerator Threshold | 90% |
| Minimum Coolant Temperature | 75 °C |
| Lower Retard Window | 100 RPM |
| Upper Retard Window | 100 RPM |
| Lower Ignition Angle | −20.25° |
| Upper Ignition Angle | −30° |
| Activation Input | Clutch |

The activation input is configured in the patcher. The remaining eight parameters are also editable using the generated TunerPro XDF.

No on-car RPM programming, pedal programming sequence, tachometer sweep or runtime target capture is included.

---

## ⚡ Two-Stage Soft Cut & OEM Cut

Example with the default nominal calibration and all activation gates satisfied:

| Engine Speed | LC Mode | LC Intervention |
|:---|:---|:---|
| Below 3400 RPM | STOCK | No LC angle override or cut request |
| 3400 to below 3500 RPM | LOWER RETARD | −20.25° ignition target |
| 3500 to below 3600 RPM | UPPER RETARD | −30° ignition target |
| 3600 RPM and above | OEM CUT | Output-disable request; no LC angle override |

```text
                  3400 RPM       3500 RPM       3600 RPM
                      │              │              │
 STOCK ───────────────┤ LOWER RETARD ├ UPPER RETARD ├── OEM CUT
                      │   −20.25°    │    −30°      │   0x9A
                      │              │              │
                Target − Lower     Target      Target + Upper
```

The ignition values are absolute angles, not offsets subtracted from the stock angle. A zero angle calibration skips the override. Actual boundaries and angles depend on ECU signal scaling and quantization.

When RPM drops below the upper threshold, or an activation gate fails, the patch stops forcing the OEM cut command; the stock command path remains available.

> **The cut is not requested simply because Launch RPM is reached. The threshold is Launch RPM + Upper Window.**

---

## 🧠 C166 / C167 Assembly Internals

The following listings are **symbolic reconstructions of the emitted instructions and detected OEM byte patterns**, not an address-resolved disassembly of a particular ECU BIN. Memory operands, segment values and branch destinations are represented by symbolic names because they vary with firmware and relocation. Selected fixed instruction bytes are included for reference. Register/condition-code notation follows the C166 instruction set.

### 1️⃣ Two-Stage Ignition Retard

After the activation gates pass, `R5` contains the FLASH-calibrated launch RPM in raw ECU units. The following excerpt shows the lower and upper window comparisons and the ignition output writes. `SEG_*` and `OFF_*` are symbolic segment and offset operands.

```asm
; --- LC ignition window selection ---
        EXTS    #SEG_NMOT, #1
        MOV     R4, OFF_NMOT_W
        CMP     R4, R5
        JMPA    cc_UGE, LC_ANGLE_UPPER

; --- Lower RPM window ---
        EXTS    #SEG_CAL_LOWER_WINDOW, #1
        MOV     R6, OFF_CAL_LOWER_WINDOW
        SUB     R5, R6
        CMP     R4, R5
        JMPA    cc_ULT, LC_ANGLE_EXIT

        MOV     R4, #0000h
        EXTS    #SEG_CAL_LOWER_ANGLE, #1
        MOVBZ   R4, OFF_CAL_LOWER_ANGLE
        JMPA    cc_UC, LC_ANGLE_WRITE

; --- Upper RPM window ---
LC_ANGLE_UPPER:
        EXTS    #SEG_CAL_UPPER_WINDOW, #1
        MOV     R6, OFF_CAL_UPPER_WINDOW
        ADD     R5, R6
        EXTS    #SEG_NMOT, #1
        MOV     R4, OFF_NMOT_W
        CMP     R4, R5
        JMPA    cc_UGE, LC_ANGLE_EXIT

        MOV     R4, #0000h
        EXTS    #SEG_CAL_UPPER_ANGLE, #1
        MOVBZ   R4, OFF_CAL_UPPER_ANGLE

; --- Ignition output override ---
LC_ANGLE_WRITE:
        CMP     R4, #0000h
        JMPA    cc_EQ, LC_ANGLE_EXIT
        EXTS    #SEG_ZWOUTAR_0, #1
        MOVB    OFF_ZWOUTAR_0, RL4
        EXTS    #SEG_ZWOUTAR_1, #1
        MOVB    OFF_ZWOUTAR_1, RL4
        EXTS    #SEG_ZWOUTAR_2, #1
        MOVB    OFF_ZWOUTAR_2, RL4
        EXTS    #SEG_ZWOUTAR_3, #1
        MOVB    OFF_ZWOUTAR_3, RL4
        EXTS    #SEG_ZWOUT, #1
        MOVB    OFF_ZWOUT, RL4

LC_ANGLE_EXIT:
        POP     R6
        POP     R5
        POP     R4
        POP     PSW
        MOV     R12, #ZWOUTAR_NEAR   ; displaced OEM instruction
        RETS
```

The patch writes directly to `zwout` and all four `zwoutar` entries. It does not modify the KFZW/KFZW2 ignition maps.

### 2️⃣ OEM Cut Threshold

Once the LC activation gates have passed, the cut wrapper compares `nmot_w` against the calibrated launch target plus the upper window.

```asm
        EXTS    #SEG_CAL_UPPER_WINDOW, #1
        MOV     R6, OFF_CAL_UPPER_WINDOW
        ADD     R5, R6
        EXTS    #SEG_NMOT, #1
        MOV     R4, OFF_NMOT_W
        CMP     R4, R5
        JMPA    cc_ULT, LC_CUT_STOCK

; --- LC cut request ---
        POP     R6
        POP     R5
        POP     R4
        POP     PSW
        MOVB    RL4, #09Ah           ; E7 F8 9A 00
        RETS                        ; DB 00

; --- Original ECU behavior ---
LC_CUT_STOCK:
        POP     R6
        POP     R5
        POP     R4
        POP     PSW
        MOVB    RL4, OEM_COMMAND    ; F3 F8 xx xx
        RETS
```

At or above the upper threshold, the wrapper substitutes `0x9A` for the byte normally read from the OEM command variable. If LC is inactive or below the cut threshold, the original instruction is executed instead. No independent timed output-cut routine is installed.

### 3️⃣ Original Bosch Output-Disable Command Consumer

The stock byte pattern detected by the patcher contains the following instruction sequence:

```asm
        MOVB    RL4, OEM_COMMAND    ; F3 F8 xx xx
        CMPB    RL4, #09Ah          ; 47 F8 9A 00
        JMPR    cc_NE, OEM_NORMAL   ; 3D 05
        MOV     R4, #00FFh          ; E6 F4 FF 00
        MOV     OEM_OUTPUT_MASK, R4 ; F6 F4 xx xx
        JMPR    cc_UC, OEM_CONTINUE ; 0D 02

OEM_NORMAL:
        ; Original alternative mask assignment (F6 8E xx xx)
OEM_CONTINUE:
        ; Original downstream ECU logic
```

The original `MOVB RL4, OEM_COMMAND` is replaced by a far call to the LC cut wrapper. The remaining OEM command consumer is left unchanged. This allows the patch to request output disable through the existing Bosch path rather than implementing a separate low-level output driver.

The exact downstream mapping of mask `0x00FF` to ignition and/or injection outputs has not been independently established from this Python file alone. It must be traced in the target ECU firmware before classifying the intervention as fuel cut, ignition cut, or both.

### 4️⃣ `B_kr` Branch Integration

A third hook selects the original `B_kr`-clearing branch while the LC cut condition is active. Otherwise it preserves the displaced original branch behavior. This is a modification to one detected branch, not evidence that every knock-control path is disabled. Its effects require target-firmware and bench validation.

The detected OEM branch and the corresponding wrapper can be represented as follows:

```asm
; OEM branch (symbolic)
        BSET    B_kr
        JMPR    cc_UC, OEM_KR_CONTINUE
OEM_KR_CLEAR:
        BCLR    B_kr
OEM_KR_CONTINUE:
        ; Original downstream logic

; LC wrapper excerpt, after checking the cut condition
LC_KR_CUT:
        POP     R6
        POP     R5
        POP     R4
        POP     PSW
        JMPS    #SEG_OEM_KR_CLEAR, OFF_OEM_KR_CLEAR

LC_KR_STOCK:
        POP     R6
        POP     R5
        POP     R4
        POP     PSW
        BSET    B_kr
        JMPS    #SEG_OEM_KR_CONTINUE, OFF_OEM_KR_CONTINUE
```

The wrapper is reached from the intercepted `BSET` / `JMPR` pair; the original `BCLR` path is retained. The listing omits the shared LC condition checks and uses symbolic bit addresses and destinations.


---

## 🧩 Runtime Integration

| Hook | Role | Transfer |
|:---|:---|:---|
| `angle` | Ignition output override (`zwout` / `zwoutar`) | `CALLS` |
| `cut` | OEM output-disable command substitution | `CALLS` |
| `knock` | Selects the detected `B_kr` branch | `JMPS` |

Hook addresses and free FLASH space are detected for the supplied firmware. The implementation uses a 20-byte FLASH calibration block, a V4 metadata marker, preserved original hook bytes and a code hash. It does not allocate private RAM for a mutable target RPM.

The program does not implement an independent timed cut, modify NMAX or install a new low-level output driver. This is not the Selective MultiMap LC patcher; it does not offer per-bank configuration or a MultiMap dispatcher.

---

## 📁 Required Input Files

### 📄 ECU BIN

```text
032LQ.bin
```

Requirements: supported Bosch ME7.5, 1 MiB (1,048,576 bytes), four-cylinder ignition array and compatible hook structures.

### 📋 Matching ME7Info Definition

```text
032LQ.ecu
```

The `.ecu` must already exist and match the BIN. Generate it separately with ME7Info if necessary. The patcher looks for a same-name `.ecu`, or uses the only `.ecu` in the input directory. Use `--ecu` to select an explicit file.

No MultiMap CSV is required.

---

## 🗂️ Automatic ECU Variable Detection

The patcher validates Bosch hardware/software identifiers, VAG part number and software version against the `.ecu` identification records. It does not automatically invoke ME7Info or ME7Check.

Required signals include:

| Signal | Purpose |
|:---|:---|
| `nmot_w` | Engine speed (fine resolution) |
| `nmot` | Coarse engine speed used for OEM branch detection |
| `vfzg` / supported alternatives | Vehicle speed |
| `wped` or derived `dwped + 2` | Accelerator position |
| `tmot` / supported alternatives | Coolant temperature |
| `B_kuppl` | Clutch switch |
| `B_br` | Brake switch |
| `B_kr` | Knock-related branch signal |
| `zwout` | Ignition output angle |
| `zwoutar_0` … `zwoutar_3` | Individual cylinder ignition outputs |

The addresses, widths, masks and scaling are resolved from the supplied ECU definition, subject to the patcher's supported layouts. Both pedal switch definitions are required even if only one is selected.

---

## 🛡️ Patch Validation

- ✅ BIN size and ECU identity validation
- ✅ Required signal layout and scaling checks
- ✅ Runtime DPP initialization detection
- ✅ Unique OEM ignition, cut and knock hook detection
- ✅ Hook overlap and nearby branch checks
- ✅ Aligned free FLASH area detection within one code segment
- ✅ Existing LC marker and reference-pattern checks
- ✅ Generated code and metadata verification
- ✅ Calibration round-trip checks
- ✅ Protected-region verification after ME7Sum

Unknown or ambiguous supported patterns cause the patcher to stop instead of guessing addresses. Static validation and checksum correction are not hardware or vehicle validation.

---

## 🔄 Existing LC Reconfiguration

```text
Input BIN
    │
    ├── No supported LC marker → New installation
    ├── Valid V4 marker         → FLASH calibration update
    └── Supported V3 marker     → Controlled migration to V4
```

Existing V4 code, hash and hook targets are checked before updating its FLASH calibration. A second runtime is not stacked onto an existing V4 installation. Unsupported V1/V2 markers or detected reference LC patches are rejected.

---

## 📊 Automatic TunerPro XDF

The generated XDF points directly to the allocated FLASH calibration block:

```text
Launch RPM
Vehicle speed threshold
Accelerator threshold
Minimum coolant temperature
Lower retard window
Upper retard window
Lower ignition angle
Upper ignition angle
```

The activation input is patcher-only and is not one of the eight XDF constants. Use the XDF generated for the corresponding patched BIN. After editing the BIN in TunerPro, correct its checksums and revalidate it.

---

## ✅ Automatic Checksum Correction

The patcher searches for `me7sum.exe` or `me7sum` beside the script or input BIN. Alternatively, specify the executable with `--me7sum`.

A successful correction produces a separate `_CSOK.bin`. The patcher checks the exit code, output size and protected LC regions. If correction fails or the tool is not found, the uncorrected BIN is preserved for diagnosis and no valid CSOK output is reported.

> **Never treat an uncorrected BIN as flash-ready. A CSOK filename is not proof of vehicle compatibility. Independent ME7Check verification and controlled bench validation are still required.**

---

## 📦 Generated Files

Illustrative output names:

```text
032LQ_LC.bin         Patched BIN (uncorrected)
032LQ_LC.xdf         TunerPro calibration definition
032LQ_LC.log         Human-readable technical report
032LQ_LC.json        Structured technical report
032LQ_LC_CSOK.bin    Optional checksum-corrected BIN
```

Existing output files are not overwritten. Reconfiguration can generate `_LC_2`, `_LC_3`, etc.

---

## 🖥️ Console Workflow

```text
Load BIN + matching .ecu
          │
          ▼
Validate ECU identity and signals
          │
          ▼
Select or edit LC configuration
          │
          ▼
Detect / validate existing hooks
          │
          ▼
Install or reconfigure LC runtime
          │
          ▼
Generate BIN + XDF
          │
          ▼
ME7Sum (if available)
          │
          ▼
Write LOG + JSON reports
```

---

## 🚀 Usage

### Interactive console

```bash
python3 LDRXN_Launch_Control_V4_2.py 032LQ.bin --ecu 032LQ.ecu
```

### Structural check without writing files

```bash
python3 LDRXN_Launch_Control_V4_2.py 032LQ.bin --ecu 032LQ.ecu --dry-run --defaults
```

### Command-line options

```bash
python3 LDRXN_Launch_Control_V4_2.py --help
```

On Windows, use `python` or `py -3` in place of `python3`, depending on your Python installation. The script name above assumes the local filename does not contain a download suffix such as `(1)`.

---

## 🐧 Linux Installation

```bash
sudo apt update
sudo apt install python3
```

If using the Windows checksum executable on Linux, Wine is additionally required. For a native Linux `me7sum`, Wine is not required. No third-party Python packages are needed.

---

## 📁 Project Structure

Example local workspace (not a verified listing of the remote repository):

```text
ME7.5-LC-Soft-Cut/
│
├── LDRXN_Launch_Control_V4_2.py
├── README.md
├── me7sum.exe                  # Optional external tool
├── 032LQ.bin                   # User-supplied test firmware
└── 032LQ.ecu                   # Matching definition
```

---

## 🧪 Technical Reports

The text log and JSON report include ECU identity, signal addresses and scaling, detected hook offsets, original and replacement bytes, code and FLASH calibration addresses, encoded parameters, protected regions, SHA-256 hashes and validation limits. Checksum status and output filenames are added when writing the reports.

---

## ⚠️ Important

- This version remains a BENCH build; compatibility is not guaranteed for every ME7.5 software version.
- The exact physical outputs associated with the OEM mask must be traced in the target firmware before describing the intervention as fuel cut, ignition cut or both.
- No separate cut hysteresis, LC duration limiter, EGT-specific gate or NLS is implemented.
- Brake activation does not establish full DSG integration.
- The assembly examples are symbolic reconstructions, not a real address-resolved disassembly of a specific patched BIN.

---

## 🛡️ Disclaimer

This software modifies executable **Bosch ME7.5 ECU firmware** and is intended for educational, research and development purposes.

> 💾 **Always keep an untouched backup of the original firmware.**

Launch Control and ignition-retard strategies can increase thermal and mechanical stress on the turbocharger, exhaust manifold, exhaust valves, catalytic converter, ignition system, clutch, transmission and drivetrain.

Checksum success does not validate engine behavior, stack/timing integrity or hardware compatibility. Do not use this experimental build on a vehicle without appropriate firmware analysis and controlled bench validation. The user is responsible for modifications and their consequences.

---

## 🤝 Contributing

Contributions are welcome!

- 🐞 Report bugs and provide relevant logs.
- 💡 Suggest improvements.
- 🔧 Submit pull requests.
- 🧪 Validate additional ME7.5 software versions in a controlled bench environment.

<p align="center">
  <a href="https://github.com/LDRXN/ME7.5-LC-Soft-Cut"><img src="https://img.shields.io/badge/OPEN-GITHUB%20REPOSITORY-181717?style=for-the-badge&amp;logo=github" alt="Open Repository"></a>
</p>

---

## 📚 Reference

[Infineon C166 Family Instruction Set Manual](https://www.keil.com/dd/docs/datashts/infineon/c166ism.pdf)

---

## 📜 License

See the repository's applicable license terms. Copyright © 2026 **LDRXN**.

---

<h2 align="center">❤️ Want to say thank you?</h2>

<p align="center">
  If this project helped you and you would like to show your appreciation,<br>
  <strong>there is no need to support me financially.</strong>
</p>

<p align="center">
  Instead, if you are willing and able, please consider supporting organizations<br>
  that help children and people fighting serious illnesses.
</p>

<p align="center">
  <a href="https://www.siepomaga.pl/"><img src="https://img.shields.io/badge/SUPPORT-SIEPOMAGA.PL-ff4f81?style=for-the-badge" alt="Support Siepomaga.pl"></a>
  <a href="https://cancerfighters.pl/"><img src="https://img.shields.io/badge/SUPPORT-CANCER%20FIGHTERS-e30613?style=for-the-badge" alt="Support Cancer Fighters"></a>
</p>

<p align="center">
  <strong>Thank you for using my project. ❤️</strong>
</p>

<p align="center">
  If it helped you, consider helping someone who truly needs it.<br>
  Even a small contribution can make a meaningful difference.
</p>

---

<p align="center">
  <strong>Bosch ME7.5 LC Soft Cut</strong><br>
  Made by LDRXN
</p>
