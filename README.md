# nRF52840 DK DW1000 SS-TWR

This repository is a minimal Zephyr app for `DW1000/DWM1000`
single-sided two-way ranging (SS-TWR) from an `nrf52840dk` over `SPI`.

The application:

- configures `spi2` on the DK
- initializes the DW1000 through direct register access
- supports a compile-time `tag` or `anchor` role
- exchanges `POLL` / `RESP` frames
- uses hardware TX/RX timestamps for distance calculation

## Wiring In This Repo

The current overlay keeps the SPI pins already used in the project:

- `SCK`  -> `P1.10`
- `MISO` -> `P1.11`
- `MOSI` -> `P1.12`
- `CS`   -> `P1.13`
- `RSTn` -> `P1.14`
- `IRQ`  -> `P1.8`

If your DWM1000 uses different GPIOs, update
`boards/nrf52840dk_nrf52840.overlay`.

## Build

```bash
west build -p -b nrf52840dk/nrf52840 -- -DDW1000_ROLE=tag
west build -p -b nrf52840dk/nrf52840 -- -DDW1000_ROLE=anchor
west flash
```
