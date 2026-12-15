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
| 0 | 2 | 6 | b7 | b7 | 0 | 0 | k=0 | 0001 | INF 100 | 1 | 0 | 0 |
| 1 | 3 | 5 | b6 | b6 | 1 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 2 | 4 | 4 | b5 | b5 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 3 | 5 | 3 | b4 | b4 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 4 | 6 | 2 | b3 | b3 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 5 | 7 | 1 | b2 | b2 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 6 | 8 | 0 | b1 | b1 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 7 | 9 | 7 | b0 | b0 | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 8 | 10 | 7 | b7 | - | 1 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 9 | 11 | 7 | b7 | - | 0 | 1 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 10 | 12 | 7 | b7 | - | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 1 | 0 |
| 11 | 13 | 7 | b7 | - | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 1 |
| 12 | 14 | 7 | b7 | - | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 13 | 15 | 7 | b7 | - | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 14 | 16 | 7 | b7 | - | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 15 | 17 | 7 | b7 | - | 0 | 0 | k=0 | 0001 | INF 100 | 0 | 0 | 0 |
| 16 | 18 | 7 | b7 | - | 0 | 0 | k=1 | 0002 | INF 100 | 0 | 0 | 0 |
| 17 | 19 | 7 | b7 | - | 0 | 0 | k=1 | 0002 | INF 100 | 0 | 0 | 0 |
| 18 | 20 | 6 | b7 | b7 | 0 | 0 | k=1 | 0002 | INF 100 | 1 | 0 | 0 |

## compact compute table (cycle from last pixel)

| Cycle (from last pixel) | Bit on sel_WL | sel_BL: columns on in each PE | sel_COL_MUX | What happens |
|---|---|---|---|---|
| 1 | - | k=0: 0, 16, 32, 48 | 0001 | Preload: column 0 selected, mux input 0, mode still HIZ, no plane on the rows yet |
| 2 | b7 | k=0: 0, 16, 32, 48 | 0001 | Bit b7 of all 256 pixels on the rows. ADC g of each PE converts column 16g+0 (0, 16, 32, 48). DSA accumulators cleared |
| 3 | b6 | k=0: 0, 16, 32, 48 | 0001 | Bit b6 |
| 4 | b5 | k=0: 0, 16, 32, 48 | 0001 | Bit b5 |
| 5 | b4 | k=0: 0, 16, 32, 48 | 0001 | Bit b4 |
| 6 | b3 | k=0: 0, 16, 32, 48 | 0001 | Bit b3 |
| 7 | b2 | k=0: 0, 16, 32, 48 | 0001 | Bit b2 |
| 8 | b1 | k=0: 0, 16, 32, 48 | 0001 | Bit b1 |
| 9 | b0 | k=0: 0, 16, 32, 48 | 0001 | Bit b0 |
| 10-17 | b7 | k=0: 0, 16, 32, 48 | 0001 | Boundary, conversions not used. Tree adds b0, then activation of column 0 at cycle 12: 16 results, columns 0, 16, 32, 48 of the 4 PEs. b7 is back on the rows, ready for the next column |
| 18-19 | b7 | k=1: 1, 17, 33, 49 | 0002 | sel_BL and sel_COL_MUX move to column 1 together, 2 cycles to settle before its b7 |
| 20 | b7 | k=1: 1, 17, 33, 49 | 0002 | Bit b7 of all 256 pixels on the rows. ADC g of each PE converts column 16g+1 (1, 17, 33, 49). DSA accumulators cleared |
| 21 | b6 | k=1: 1, 17, 33, 49 | 0002 | Bit b6 |
| 22 | b5 | k=1: 1, 17, 33, 49 | 0002 | Bit b5 |
| 23 | b4 | k=1: 1, 17, 33, 49 | 0002 | Bit b4 |
| 24 | b3 | k=1: 1, 17, 33, 49 | 0002 | Bit b3 |
| 25 | b2 | k=1: 1, 17, 33, 49 | 0002 | Bit b2 |
| 26 | b1 | k=1: 1, 17, 33, 49 | 0002 | Bit b1 |
| 27 | b0 | k=1: 1, 17, 33, 49 | 0002 | Bit b0 |
| 28-35 | b7 | k=1: 1, 17, 33, 49 | 0002 | Boundary, conversions not used. Tree adds b0, then activation of column 1 at cycle 30: 16 results, columns 1, 17, 33, 49 of the 4 PEs. b7 is back on the rows, ready for the next column |
| 36-37 | b7 | k=2: 2, 18, 34, 50 | 0004 | sel_BL and sel_COL_MUX move to column 2 together, 2 cycles to settle before its b7 |
| 38-45 | b7 to b0 | k=2: 2, 18, 34, 50 | 0004 | 8 bits, one per cycle. ADC g of each PE converts column 16g+2 (2, 18, 34, 50) |
| 46-53 | b7 | k=2: 2, 18, 34, 50 | 0004 | Boundary, conversions not used. Tree adds b0, then activation of column 2 at cycle 48: 16 results, columns 2, 18, 34, 50 of the 4 PEs. b7 is back on the rows, ready for the next column |
| 54-55 | b7 | k=3: 3, 19, 35, 51 | 0008 | sel_BL and sel_COL_MUX move to column 3 together, 2 cycles to settle before its b7 |
| 56-271 | b7 ... b0 | k=3 ... 14 | 0008 ... 4000 | Same 18-cycle pattern for columns 3 to 14, sel_COL_MUX moves one bit per column |
| 272-279 | b7 to b0 | k=15: 15, 31, 47, 63 | 8000 | 8 bits, one per cycle. ADC g of each PE converts column 16g+15 (15, 31, 47, 63) |
| 280-289 | b7 | k=15: 15, 31, 47, 63 | 8000 | Boundary, conversions not used. Tree adds b0, then activation of column 15 at cycle 282: 16 results, columns 15, 31, 47, 63 of the 4 PEs. Last column, so no move |
| 290 | b7 | none | 0000 | INF over: sel_BL and sel_COL_MUX back to 0, mode back to HIZ |
| 291 | - | none | 0000 | sel_WL back to 0 one cycle later; all selectors idle |
