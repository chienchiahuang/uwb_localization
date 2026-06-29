# nRF52840 DK DW1000 DS-TWR

Minimal Zephyr application for `DW1000/DWM1000`
double-sided two-way ranging (DS-TWR) on an `nrf52840dk` over `SPI`.

- Configures `spi2` on the DK
- Initializes the DW1000 through direct register access
- Supports a compile-time `tag` or `anchor` role
- Exchanges `POLL` / `RESP` / `FINAL` frames
- Uses hardware TX/RX timestamps for distance calculation

## Prerequisites

- Docker
- Flash tool: `nrfjprog` or `JLinkExe`

## Wiring

| Signal | Pin    |
|--------|--------|
| SCK    | P1.10  |
| MISO   | P1.11  |
| MOSI   | P1.12  |
| CS     | P1.13  |
| RSTn   | P1.14  |
| IRQ    | P1.8   |

If your DWM1000 uses different GPIOs, update
`boards/nrf52840dk_nrf52840.overlay`.

## Quick Start

```bash
# Build the Docker image (once)
make image

# Compile tag firmware
make build

# Compile anchor firmware
make build ROLE=anchor

# Flash to board
make flash
make flash ROLE=anchor

# Build and flash in one step
make build-flash ROLE=tag
```

## All Make Targets

| Target          | Description                          |
|-----------------|--------------------------------------|
| `image`         | Build the Docker image               |
| `rebuild-image` | Rebuild Docker image from scratch    |
| `build`         | Compile firmware (default: tag)      |
| `flash`         | Flash firmware to nRF52840DK         |
| `build-flash`   | Build + flash in one step            |
| `shell`         | Open interactive shell in container  |
| `clean`         | Remove build artifacts               |

Set the role with `ROLE=tag` (default) or `ROLE=anchor`.
