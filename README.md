# CAN frame and signal tools

A small Python module for classic CAN (2.0A and 2.0B). It needs no other packages.

- Builds and checks frames with 11-bit and 29-bit identifiers
- Reads and writes `candump` log lines
- Packs and unpacks signals in Intel and Motorola bit order, as DBC files number them
- Computes the 15-bit frame check sum (CRC-15)

```bash
python -m unittest discover -s tests
```

## Not here yet

- It does not read DBC files. You give each signal's start bit, length and scale yourself.
- There is no OBD-II decoding, despite the repository's name.
- No CAN FD and no bit stuffing.
- It has only been tested on made-up frames, not on a car or a real bus.
