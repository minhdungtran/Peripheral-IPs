# I²S Audio Controller

A standalone SystemVerilog I²S controller for SoC integration. Support configurable sample width, slot width, clock divider and independent TX RX.

## Architecture

<p align="center">
  <img src="docs/i2s_architecture.png" alt="I²S controller architecture showing the transmit and receive paths, FIFOs and clock generator" width="700">
</p>



## Register map


All registers are 32 bits wide and word-aligned. Offsets are in bytes from the peripheral base address.

> **Important:** Keep `DATA_WIDTH`, `SLOT_WIDTH` and `CLK_DIV` stable while `CLK_EN` is set. Software and the SoC register interface are responsible for validating these settings.

| Offset | Register    |  Access  | Description                                       |
| :----: | :---------- | :------: | :------------------------------------------------ |
| `0x00` | `CTRL`      | RW / W1P | Enable the clock, TX and RX, or flush either FIFO |
| `0x04` | `CONFIG`    |    RW    | Select the audio format and bit clock divider     |
| `0x08` | `RX_DATA_L` |    RO    | Received left sample                              |
| `0x0C` | `RX_DATA_R` |    RO    | Received right sample                             |
| `0x10` | `TX_DATA_L` |    WO    | Left sample to transmit                           |
| `0x14` | `TX_DATA_R` |    WO    | Right sample to transmit                          |
| `0x18` | `LEVEL`     |    RO    | Number of frames in each FIFO                     |
| `0x1C` | `STATUS`    |    RO    | Synchronization, FIFO flags and errors            |

`RO` = read-only · `WO` = write-only · `RW` = read/write · `W1P` = write one to generate a one-cycle pulse

### Register fields

<table>
<tr>
<td valign="top">

**CTRL · `0x00`**

|  Bits  | Field      | Access |
| :----: | :--------- | :----- |
| `31:5` | Reserved   | —      |
|  `4`   | `RX_FLUSH` | W1P    |
|  `3`   | `TX_FLUSH` | W1P    |
|  `2`   | `CLK_EN`   | RW     |
|  `1`   | `RX_EN`    | RW     |
|  `0`   | `TX_EN`    | RW     |

</td>
<td valign="top">

**CONFIG · `0x04`**

|  Bits   | Field        | Access |
| :-----: | :----------- | :----- |
| `31:20` | Reserved     | —      |
| `19:4`  | `CLK_DIV`    | RW     |
|  `3:2`  | `SLOT_WIDTH` | RW     |
|  `1:0`  | `DATA_WIDTH` | RW     |

</td>
</tr>
<tr>
<td valign="top">

**Data registers**

|  Register   | RTL mapping        |
| :---------: | :----------------- |
| `RX_DATA_L` | `rx_data_o[31:0]`  |
| `RX_DATA_R` | `rx_data_o[63:32]` |
| `TX_DATA_L` | `tx_data_i[31:0]`  |
| `TX_DATA_R` | `tx_data_i[63:32]` |

</td>
<td valign="top">

**LEVEL · `0x18`**

|  Bits   | Field      | Access |
| :-----: | :--------- | :----- |
| `31:10` | Reserved   | —      |
|  `9:5`  | `RX_LEVEL` | RO     |
|  `4:0`  | `TX_LEVEL` | RO     |

</td>
</tr>
<tr>
<td valign="top">

**STATUS · `0x1C`**

|  Bits  | Field          | Access |
| :----: | :------------- | :----- |
| `31:8` | Reserved       | —      |
|  `7`   | `RX_SYNC`      | RO     |
|  `6`   | `TX_SYNC`      | RO     |
|  `5`   | `RX_EMPTY`     | RO     |
|  `4`   | `RX_FULL`      | RO     |
|  `3`   | `TX_EMPTY`     | RO     |
|  `2`   | `TX_FULL`      | RO     |
|  `1`   | `RX_OVERFLOW`  | RO     |
|  `0`   | `TX_UNDERFLOW` | RO     |

</td>
<td valign="top">

**Width encoding**

| Code  | Sample (bits) | Slot (bits) |
| :---: | :------------ | :---------- |
| `00`  | 16            | 16          |
| `01`  | 24            | 24          |
| `10`  | 32            | 32          |
| `11`  | Reserved      | Reserved    |

</td>
</tr>
</table>

