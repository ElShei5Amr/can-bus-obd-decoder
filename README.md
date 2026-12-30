# CAN 2.0B & OBD-II Diagnostic Decoder

A zero-dependency Python toolkit for classic CAN 2.0A/2.0B frame encoding, Bosch CRC-15 verification, Vector DBC signal parsing, ISO 15765-2 (ISO-TP) multi-frame transport, and SAE J1979 OBD-II ECU simulation.

## Architecture

```mermaid
flowchart LR
    Log["SocketCAN candump / Raw Bytes"] --> Frame["can_frame.py (11/29-bit Frames & CRC-15)"]
    DBC["Vector .dbc File"] --> Parser["dbc_parser.py (BO_ / SG_ / VAL_ / Mux)"]
    Frame --> Parser
    Frame --> IsoTp["isotp.py (SF / FF / CF / Flow Control)"]
    IsoTp --> Obd["obd2_simulator.py (VirtualObdEcu Modes 01/03/04)"]
    Parser --> CLI["cli_decoder.py (decode & obd-poll CLI)"]
    Obd --> CLI
```

## Implemented Modules

- **`src/can_frame.py`**: Immutable `CanFrame` (11-bit standard & 29-bit extended IDs, RTR frames), SocketCAN `candump` line codec, Intel (`@1`) / Motorola sawtooth (`@0`) bit-field packing & unpacking, physical scaling, and Bosch CAN 2.0 CRC-15 (`0x4599`).
- **`src/dbc_parser.py`**: Vector DBC parser (`parse_dbc`) supporting `BO_`, `SG_`, `VAL_`, 29-bit extended ID flag (`0x80000000`), multiplexed signals (`M` / `m<id>`), `DbcDatabase` frame encoder/decoder, and `decode_candump_lines`.
- **`src/obd2_simulator.py`**: SAE J1979 Mode `0x01` PID codec (`0x04`, `0x05`, `0x0C`, `0x0D`, `0x0F`, `0x10`, `0x11`, `0x2F`, `0x42`), supported-PID bitmasks (`0x00`/`0x20`/`0x40`), SAE J2012 DTC codec (`P/C/B/U`), `VirtualObdEcu` (Modes `0x01`, `0x03`, `0x04`, `0x7F` NRC responses), and `ObdDiagnosticClient`.
- **`src/isotp.py`**: ISO 15765-2 transport segmentation (`segment_isotp_frames` up to 4095 bytes), stateful sequence-checked `IsoTpReassembler`, and `FlowControlConfig` (`CTS`/`WAIT`/`OVERFLOW`, block size, `STmin`).
- **`src/cli_decoder.py`**: CLI supporting `decode` (`.dbc` + `candump` log to JSON/text with optional CRC-15) and `obd-poll` (offline Mode `0x01` PIDs, DTCs, and ISO-TP Mode `0x09` VIN transfer).

## Repository Layout

```text
can-bus-obd-decoder/
├── src/
│   ├── can_frame.py
│   ├── dbc_parser.py
│   ├── obd2_simulator.py
│   ├── isotp.py
│   └── cli_decoder.py
├── tests/
│   ├── test_can_frame.py
│   ├── test_dbc_parser.py
│   ├── test_obd2_simulator.py
│   ├── test_isotp.py
│   └── test_cli_decoder.py
├── examples/
│   ├── vehicle_powertrain.dbc
│   └── diagnostic_session_demo.py
└── README.md
```

## Quick Run & Verification

Runs cleanly with the Python 3 standard library:

```bash
python -m unittest discover -s tests -v
python examples/diagnostic_session_demo.py
python src/cli_decoder.py obd-poll --pids 0x0C,0x0D,0x05,0x10,0x42 --dtcs P0300,C0035
```

### Verified Outputs

- **Unit Test Suite:** `24/24` tests passing across `test_can_frame.py` (7), `test_dbc_parser.py` (5), `test_obd2_simulator.py` (4), `test_isotp.py` (5), and `test_cli_decoder.py` (3).
- **Demo (`diagnostic_session_demo.py`):** Encodes/decodes `ENGINE_STATUS` (`0x200`), `STEERING_AND_BRAKE` (`0x310`), and multiplexed 29-bit `J1939_THERMAL_MUX` (`0x18FEF100`) with CRC-15, executes Mode `01`/`03`/`04` OBD-II polling, and reassembles a 20-byte ISO-TP Mode `0x09` VIN (`WBA3A5C55CF256891`).
- **Scope Limits:** Classic CAN 2.0A/2.0B (up to 8-byte frames; CAN FD not yet modeled) and simulated offline SocketCAN/virtual ECU streams.

---
Author: **Amr Yasser**  
Email: amrosalem.2005@gmail.com | GitHub: https://github.com/ElShei5Amr | Portfolio: https://elshei5amr.github.io/amr-yasser-portfolio/ | LinkedIn: https://www.linkedin.com/in/amr-yasser-mechatronics/
