# Wiring and pneumatics: KR C4 compact <-> pneumatic gripper (P7)

> **Safety and authority.** This is a reference design for planning and simulation. All work
> inside or on the KR C4 cabinet is done by a qualified electrician or the lab owner, never by
> students (roadmap Ch. 10). Module types, terminal numbers and $IN/$OUT indices are **unknown
> until the P0 read-only inventory** and are marked VERIFY. Nothing here bypasses or modifies
> KUKA's safety circuits (e-stop, enabling switch, safety controller).

## 1. Signal list (fill in from the P0 inventory, then copy to docs/templates/io_map.md)

| Signal | Dir | Level | KR C4 index | Safe state | ROS / app name |
|---|---|---|---|---|---|
| GRIP_CLOSE (valve coil 14) | DO | 24 V DC, PNP | $OUT[VERIFY] | de-energised | `/io/gripper_close` |
| GRIP_OPEN (valve coil 12) | DO | 24 V DC, PNP | $OUT[VERIFY] | de-energised | `/io/gripper_open` |
| JAW_CLOSED (reed switch) | DI | 24 V DC, PNP | $IN[VERIFY] | - | `/io/jaw_closed` |
| JAW_OPEN (reed switch) | DI | 24 V DC, PNP | $IN[VERIFY] | - | `/io/jaw_open` |
| AIR_OK (pressure switch, optional) | DI | 24 V DC, PNP | $IN[VERIFY] | - | `/io/air_ok` |

## 2. Electrical (24 V DC, PNP logic)

```
 KR C4 compact digital I/O module (VERIFY type, e.g. a 24 V PNP DO/DI module on the bus)
 ┌──────────────────────────────┐
 │ DO  GRIP_CLOSE ──────────────┼──► valve coil 14 (+) ──┐
 │ DO  GRIP_OPEN  ──────────────┼──► valve coil 12 (+) ──┤   coils with suppression
 │ 0 V (GND)      ──────────────┼───────────────────────┴── (LED + diode/varistor plugs)
 │                              │
 │ 24 V sensor supply ──────────┼──► reed JAW_CLOSED (brown) ── black ──► DI JAW_CLOSED
 │                              │──► reed JAW_OPEN   (brown) ── black ──► DI JAW_OPEN
 │ 0 V            ──────────────┼──► reed switches (blue)
 └──────────────────────────────┘
```

Rules
- Use the controller's I/O supply only within its rated current; otherwise an external 24 V
  SELV supply with common 0 V, fused per circuit (**VERIFY** module current rating).
- Valve coils need suppression (diode or varistor connectors); never switch inductive loads bare.
- Robot-mounted cables: highly flexible, rated for torsion; route through the arm's internal
  energy supply only if your variant has it (**VERIFY** nameplate), else a light dress pack with
  slack for A4 +-175 deg and A6 +-350 deg.
- Label both ends of every conductor with the signal name from the table.

## 3. Pneumatics

```
 shop air ─► FRL unit (filter, regulator 4-6 bar, lubricator off) ─► manual dump valve
          ─► 5/2 double-solenoid (bistable) valve ─┬─ port 4 ─► gripper CLOSE
                                                    └─ port 2 ─► gripper OPEN
          (+ pilot-operated check valves at the gripper ports if "hold on air loss" is required)
```

- 5/2 **bistable** valve: keeps its last position on power loss, so the gripper keeps holding
  on an e-stop; check valves add hold on air loss. A monostable valve would open on power loss.
- Exhausts with silencers / flow controls to set jaw speed (meter-out).
- Tube 4 mm or 6 mm OD per gripper port size; secure with spiral wrap along the arm.

## 4. Commissioning checklist (lab owner present)

1. Power off; check every conductor against the table (continuity, no shorts to 0 V / PE).
2. Air only: operate the valve manually; jaws move, reed switches toggle (multimeter / LEDs).
3. Power on, robot in T1, drives off: toggle each $OUT from the smartPAD, confirm the right coil
   and the right jaw motion; read each $IN.
4. E-stop with the gripper closed on a part: the part must stay held.
5. Record the final $IN/$OUT indices in `docs/templates/io_map.md` and `krc_files/CHANGELOG.md`.
6. Only then connect the I/O to ROS (RSI digital I/O or EKI, decided in ADR-0002) and swap the
   virtual gripper backend.
