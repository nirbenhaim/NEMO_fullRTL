## PROG selectors (cycle accept+1)

sel_WL = 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0020 0000 0000
sel_BL = 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0000 0080 0000 0000 0000 0000
wl_idx = 37, bl_idx = 71

## sel_WL per plane, column 0

b7  FFFF FFFF FFFF FFFF FFFF FFFF FFFF FFFF 0000 0000 0000 0000 0000 0000 0000 0000
b6  FFFF FFFF FFFF FFFF 0000 0000 0000 0000 FFFF FFFF FFFF FFFF 0000 0000 0000 0000
b5  FFFF FFFF 0000 0000 FFFF FFFF 0000 0000 FFFF FFFF 0000 0000 FFFF FFFF 0000 0000
b4  FFFF 0000 FFFF 0000 FFFF 0000 FFFF 0000 FFFF 0000 FFFF 0000 FFFF 0000 FFFF 0000
b3  FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00 FF00
b2  F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0 F0F0
b1  CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC CCCC
b0  AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA AAAA

## sel_BL / sel_COL_MUX per column position

k= 0  sel_COL_MUX = 0001  sel_BL = 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001 0001
k= 1  sel_COL_MUX = 0002  sel_BL = 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002 0002
k= 2  sel_COL_MUX = 0004  sel_BL = 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004 0004
k=15  sel_COL_MUX = 8000  sel_BL = 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000 8000

## column table (cycle from last pixel)

| j | cycle | buf_bit_sel | sel_WL | ADC converts | start | tree_result_valid | sel_BL | sel_COL_MUX | pulses | dsa_clear | act_start | act_valid |
| pre | 1 | 7 | 0 | - | 0 | 0 | k=0 | 0001 | HIZ 000 | 0 | 0 | 0 |
| 0 | 2 | 6 | b7 | b7 | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 1 | 3 | 5 | b6 | b6 | 1 | 1 | k=0 | 0001 | INF 100 | 1 | 0 | 0 |
| 2 | 4 | 4 | b5 | b5 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 3 | 5 | 3 | b4 | b4 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 4 | 6 | 2 | b3 | b3 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 5 | 7 | 1 | b2 | b2 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 6 | 8 | 0 | b1 | b1 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 7 | 9 | 7 | b0 | b0 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 8 | 10 | 6 | b7 | b7 | 1 | 1 | k=1 | 0002 | INF 100 | 0 | 0 | 0 |
| 9 | 11 | 5 | b6 | b6 | 1 | 1 | k=1 | 0002 | INF 100 | 1 | 1 | 0 |
| 10 | 12 | 4 | b5 | b5 | 1 | 1 | k=1 | 0002 | INF 100 | 0 | 0 | 1 |

## compact compute table (cycle from last pixel)

| Cycle (from last pixel) | Bit on sel_WL | sel_BL: columns on in each PE | sel_COL_MUX | What happens |
|---|---|---|---|---|
| 1 | - | k=0: 0, 16, 32, 48 | 0001 | Preload: column 0 selected, mux input 0, mode still HIZ, no plane on the rows yet |
| 2 | b7 | k=0: 0, 16, 32, 48 | 0001 | Bit b7 of all 256 pixels on the rows. ADC g of each PE converts column 16g+0 (0, 16, 32, 48) |
| 3 | b6 | k=0: 0, 16, 32, 48 | 0001 | Bit b6. DSA loads the first tree result of column 0 |
| 4 | b5 | k=0: 0, 16, 32, 48 | 0001 | Bit b5 |
| 5 | b4 | k=0: 0, 16, 32, 48 | 0001 | Bit b4 |
| 6 | b3 | k=0: 0, 16, 32, 48 | 0001 | Bit b3 |
| 7 | b2 | k=0: 0, 16, 32, 48 | 0001 | Bit b2 |
| 8 | b1 | k=0: 0, 16, 32, 48 | 0001 | Bit b1 |
| 9 | b0 | k=0: 0, 16, 32, 48 | 0001 | Bit b0 |
| 10 | b7 | k=1: 1, 17, 33, 49 | 0002 | Bit b7 of all 256 pixels on the rows. ADC g of each PE converts column 16g+1 (1, 17, 33, 49). The tree adds b0 of column 0 in parallel |
| 11 | b6 | k=1: 1, 17, 33, 49 | 0002 | Bit b6. DSA loads the first tree result of column 1. act_start: activation of column 0 |
| 12 | b5 | k=1: 1, 17, 33, 49 | 0002 | Bit b5. act_valid: column 0 stored |
| 13 | b4 | k=1: 1, 17, 33, 49 | 0002 | Bit b4 |
| 14 | b3 | k=1: 1, 17, 33, 49 | 0002 | Bit b3 |
| 15 | b2 | k=1: 1, 17, 33, 49 | 0002 | Bit b2 |
| 16 | b1 | k=1: 1, 17, 33, 49 | 0002 | Bit b1 |
| 17 | b0 | k=1: 1, 17, 33, 49 | 0002 | Bit b0 |
| 18-25 | b7 to b0 | k=2: 2, 18, 34, 50 | 0004 | 8 bits, one per cycle. ADC g of each PE converts column 16g+2 (2, 18, 34, 50). Column 1 finishes in parallel |
| 26-121 | b7 ... b0 | k=3 ... 14 | 0008 ... 4000 | Same 8-cycle pattern for columns 3 to 14, back to back; sel_COL_MUX moves one bit per column |
| 122-129 | b7 to b0 | k=15: 15, 31, 47, 63 | 8000 | 8 bits, one per cycle. ADC g of each PE converts column 16g+15 (15, 31, 47, 63). Column 14 finishes in parallel |
| 130 | b7 | k=15: 15, 31, 47, 63 | 8000 | Mode INF, tree adds b0 of column 15 |
| 131 | - | none | 0000 | Mode HIZ, act_start: activation of column 15 |
| 132 | - | none | 0000 | Mode HIZ, act_valid: column 15 stored |
| 133 | - | none | 0000 | Mode HIZ, compute_done |
| 134 | - | none | 0000 | Mode HIZ, irq: all 16 columns stored, RESULT |
| 135 | - | none | 0000 | Mode HIZ, IDLE |
