# BioRLE-1 Formal Verification

SymbiYosys proofs for the four BioRLE-1 sub-modules. Properties live inside each
RTL file under `` `ifdef FORMAL `` (ignored by synthesis and by the Tiny Tapeout flow).

| Job | What is proven (unbounded, k-induction) |
|-----|------------------------------------------|
| `biorle1_out.sby` | Every byte accepted by the UART is transmitted in arrival order, or it is dropped **and** the sticky `overrun` flag is raised (BUG-01, BUG-02). Counters stay in range; the line idles high. Run with `BAUD_DIV = 2` to keep frames short (the logic is independent of the divider value). |
| `biorle1_rle.sby` | Sample conservation: every delta received is emitted in a (value, count) pair, still pending in the current run, or buffered. A value byte is always followed by its count byte; counts are never zero. Assumes deltas are >= 4 cycles apart (the chip guarantees >= 432). |
| `biorle1_delta.sby` | The encoder state always equals the decoder's running reconstruction (BUG-05); in-range differences are encoded exactly without the overflow flag; out-of-range differences raise it. Compress mode. |
| `biorle1_spi_rx.sby` | At most one sample per CS_N window and the bit counter never exceeds 72 (BUG-06). |

Run locally (OSS CAD Suite) with `sby -f biorle1_out.sby` etc., or rely on the
`formal` GitHub Actions workflow in the submission repository.
