# 57: Rev 2.0 key-part stock and price snapshot (DigiKey, read-only)

Live check, 2026-11-19 (research loop, item 1 of `RESEARCH_QUEUE.md`), through the local DigiKey tool; nothing ordered. **Doesn't affect Δmax or the FTTI.** Two items (K2 relay, LTC4380 grade) need the user's attention before any order.

## 1. Snapshot (quantity 1 price, DigiKey stock)

| Part | Role | Stock | Price | Note |
|---|---|---|---|---|
| TPS65381AQDAPRQ1 | Safety PMIC ×2 | 1,430 | $6.79 | Fine |
| F280049CPZQR | CH-A MCU | **36** | $17.86 | Low stock: buy early or from TI |
| TMS5700432BPZQQ1 | CH-B MCU | 771 | $18.05 | Fine |
| TCAN1044AVDRQ1 | CAN ×2 | **0** | $1.05 | Buy from TI direct (as docs/11 said) |
| TLV9064QPWRQ1 | Op-amps ×3 | **0** | $2.53 | TI direct; TLV9064IPWR (37,901, $1.84) is the bench-only fallback |
| SN74LVC1G08QDBVRQ1 | AND gates ×4 | 66,214 | $0.28 | Fine |
| V23079D1003B301 | Relay K1 (TE P2) | 3,012 | $4.53 | Fine |
| **TX2SA-12V-Z** | Relay K2 (Panasonic) | **10** (was 244 on 2026-11-15) | $2.31 | **Stock nearly gone: decide K2 soon or pick a second-vendor alternative** |
| 1-776087-1 / 776087-1 | AMPSEAL 23 header, gold / tin | 202 / 1,712 | $20.47 / $10.54 | Gold recommended (docs/11 §6) |
| LTC4380HDD-1#PBF / LTC4380IDD-1#PBF | Surge stopper (docs/56 option a2) | 28 / 82 | **$11.08 / $10.13** | **Neither listing showed an automotive (AEC-Q100) grade**; ADI usually marks automotive parts with a `W` suffix: confirm the right orderable before choosing a2 |
| CSL0902VT1C | AEC-Q102 LED | 10,372 | $0.65 | Fine |
| SMDH1812B110TF/33 | PTC | **15** | $0.28 | Low stock |
| 5.0SMDJ24CA | TVS | 8,860 | $2.47 | Fine |

## 2. What changed since earlier docs

- **K2 relay stock fell from 244 to 10 in four days.** If K2 stays the TX2SA, buy a few now (the user's call; no order placed) or list an alternative second-vendor gold-contact DPDT relay.
- **docs/56's cost for option a2 was too low:** the LTC4380 alone is about $10–11, not $4–6 extra. Corrected in docs/56.
- The TI parts on 0 stock match docs/11 §5.2: buy from TI.com or Mouser.

## Sources

- DigiKey, live keyword search through `~/tools/digikey_mcp` on 2026-11-19 (cache in the scratchpad, `dk_r2bom.json`); part numbers and roles from docs/11 §5.2 and docs/56
