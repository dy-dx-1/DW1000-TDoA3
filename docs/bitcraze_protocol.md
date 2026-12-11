# Bitcraze TDoA3 protocol
This page explains the messages that TDoA3 anchors exchange, and that `TDOA3_Tag.interpret_anchor_msg()` (`src/tdoa3_tag.py`) decodes. It summarizes [Bitcraze's TDoA3 protocol page](https://www.bitcraze.io/documentation/repository/lps-node-firmware/master/protocols/tdoa3_protocol/) and adds what I found through reverse-engineering the messages. For why these messages let a passive tag localize itself, see [Theoretical principles](theoretical_principles.md#bitcrazes-tdoa3).

## Important facts about anchors in TDoA3
- **All anchors transmit at random times.** This removes the need for synchronization and lowers the risk of collisions, but they will still happen, so some packets are lost.
- **No synchronization is needed between anchors.** All are equal and on their own clock, there is no master.
- Anchors **always and only** broadcast, with destination `0xFF`. They never send a message directly to one another (not classic DS-TWR), and the tag only listens.
- All anchors do **passive Two Way Ranging** with each other, so the inter-anchor distances are known. Each broadcast embeds the info the anchor overheard from the others:
    - Suppose anchor A transmits at $t_1$ (A's clock) and B receives it at $t_2$ (B's clock). On B's next message, sent at $t_3$, it will say "I received a msg from A at $t_2$ and I send this message at $t_3$".
    - When A receives it at $t_4$, it has the round trip ($t_4 - t_1$) and B's reply time ($t_3 - t_2$), so it can compute the time of flight to B without having directly polled. A then includes it in its own broadcasts.
- **Each anchor's position is set in its firmware and broadcast at the end of its messages**, if it has one. The tag uses it for anchors that are missing from `ANCHORS` in `src/config.py`.

## Message layout
A message is the Bitcraze MAC header followed by the TDoA3 payload:

| Part | Size | Content |
|---|---|---|
| [MAC header](#mac-header) | 21 bytes | Frame control, destination (broadcast) and source anchor |
| [TDoA3 header](#tdoa3-header) | 7 bytes | Sequence number, transmit timestamp and number of remote anchors |
| [Remote anchor data](#remote-anchor-data) | `remoteCount` × 6 or 8 bytes | What the anchor heard from each other anchor |
| [Anchor position](#anchor-position-lpp) | 14 bytes, optional | The anchor's configured position |

- NOTE: Messages are sent in Least Significant Byte order (little-endian). The tables below write values as numbers (e.g. `0xDC41`) for clarity, while the [examples](#examples) show the bytes in the order they are received.
- Offsets are counted from the start of the message, the same way `interpret_anchor_msg()` indexes it.

### MAC header
| Offset | Size | Field | Value |
|---|---|---|---|
| 0 | 2 | Frame control | `0xDC41` (`0x0000` on older firmware) |
| 2 | 1 | MAC sequence number | `0x00` |
| 3 | 2 | PAN ID | `0x0000` |
| 5 | 8 | Destination address | `0xBCCF0000000000FF` (broadcast) |
| 13 | 8 | Source address | `0xBCCF` followed by the 6-byte anchor ID |

- In practice, the first 13 bytes received are always `41 DC 00 00 00 FF 00 00 00 00 00 CF BC`. `interpret_anchor_msg()` ignores any message that doesn't start with them.
    - NOTE: Anchors on older firmware will have the first 2 bytes (frame control) be `0x0000` instead.
- The anchor ID is read from offsets 13 to 18.

### TDoA3 header
| Offset | Size | Field | Description |
|---|---|---|---|
| 21 | 1 | Type | `0x30` for a TDoA3 ranging packet. Other messages are ignored. |
| 22 | 1 | `seq` | Sequence number of this packet, incremented at every broadcast |
| 23 | 4 | `txTimeStamp` | When this packet was sent, in the anchor's clock: the lower 32 bits of the DW1000 timestamp |
| 27 | 1 | `remoteCount` | Number of remote anchor entries that follow, 0 to 8 |

### Remote anchor data
Starts at offset 28. It holds `remoteCount` entries, one for each anchor this anchor recently heard (at most 8). If no other anchors are seen, it's empty. Each entry is 6 bytes, or 8 bytes when it includes a distance:

| Offset in entry | Size | Field | Description |
|---|---|---|---|
| 0 | 1 | `id` | ID of the remote anchor |
| 1 | 1 bit (MSB) | `hasDistance` | 1 if the entry ends with `distance` |
| 1 | 7 bits | `seq` | Sequence number of the last packet received from that anchor |
| 2 | 4 | `rxTimeStamp` | When that packet was received, in this anchor's clock (lower 32 bits) |
| 6 | 0 or 2 | `distance` | Time of flight between the two anchors, in DW1000 ticks, plus the anchors' antenna delay (see below). Only present when `hasDistance` is 1. |

- Since entries have different sizes, the next entry starts 6 or 8 bytes later depending on the previous entry's `hasDistance`.
- Anchors that hear each other report each other, so the information should often be symmetrical between them.
- NOTE: `distance` is not a pure time of flight, it includes the antenna delay from the Bitcraze anchor firmware, equivalent to 154.6 m (~32,951 ticks). It has to be subtracted to get the actual distance between the anchors.
    - `validate_measured_TOF()` adds the same delay (`ANTENNA_OFFSET_M` in `src/tdoa3_tag.py`) to the theoretical TOF from the configured positions, to reject inter-anchor distances that don't match the layout.
    - For reference, one DW1000 tick is 1/(128 × 499.2 MHz) ≈ 15.65 ps, about 4.7 mm at the speed of light.

### Anchor position (LPP)
If the anchor has a position configured, the message ends with a 14-byte LPP (Loco Positioning Protocol) short packet:

| Offset from the end | Size | Field | Value |
|---|---|---|---|
| −14 | 1 | LPP type | `0xF0` (short packet) |
| −13 | 1 | LPP packet type | `0x01` (anchor position) |
| −12 | 12 | x, y, z | 3 little-endian 32-bit floats, in meters |

- Since its position in the message depends on the remote anchor data, `interpret_anchor_msg()` reads it from the end of the message, and only uses it if it starts with `F0 01`.

## Examples
These are the messages without the MAC header, in received byte order.

### If the anchor doesn't have info on others
```
30 01 00542c5e 00 f0 01 8fc25540 c3f5283f 713d2a40
```
| Bytes | Field | Value |
|---|---|---|
| `30` | Type | TDoA3 |
| `01` | `seq` | 1 |
| `00 54 2c 5e` | `txTimeStamp` | `0x5E2C5400` |
| `00` | `remoteCount` | 0 |
| `f0 01` | LPP header | Anchor position |
| `8f c2 55 40` `c3 f5 28 3f` `71 3d 2a 40` | x, y, z | 3.34, 0.66, 2.66 m |

### If it has info on 1 other anchor
```
30 17 000e2634 01 05 93 3c880f0a 6383 f0 01 8fc25540 c3f5283f 713d2a40
```
The header is the same as above, with `seq` = 23 and `remoteCount` = 1. The new portion is 8 bytes of info on the other anchor:

| Bytes | Field | Value |
|---|---|---|
| `05` | `id` | Anchor 5 |
| `93` | `hasDistance` / `seq` | `0x93` = `1001 0011`: `hasDistance` = 1, `seq` = 19 |
| `3c 88 0f 0a` | `rxTimeStamp` | `0x0A0F883C` |
| `63 83` | `distance` | `0x8363` = 33,635 ticks ≈ 157.8 m, so 3.2 m between the anchors once the 154.6 m antenna delay is removed |
