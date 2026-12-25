# Volvo / Polestar dev notes

## Safety tests

`opendbc/safety/tests/test_volvo.py` covers `opendbc/safety/modes/volvo.h` for CMA and SPA:
gas/brake/cruise disengage, standstill, TX allowed buses, relay malfunction, and that the
speed scale / gas thresholds match `carstate.py`.

Not tested yet because `volvo.h` doesn't check them yet: LCA_5 angle limits, RX counters/checksums.

### Setup

```bash
git clone -b master-cma-dev5 https://github.com/paper5590/opendbc   # default branch is master-cma, use dev5
cd opendbc
bash setup.sh       # bash, not source: setup.sh has set -e and will close your terminal on any error
source .venv/bin/activate
```

### Run

```bash
python -m unittest opendbc.safety.tests.test_volvo   # Volvo only, should end with OK (skipped=9)
unittest-parallel -s opendbc/safety/tests -t .       # all cars, run this if you touch common.py or safety.h
bash opendbc/safety/tests/test.sh                    # what CI runs, also requires 100% line coverage
```

### Gotchas

- `GcovrMergeAssertionError ... on multiple lines` from test.sh: stale coverage files from an older
  build or another branch. `git clean -fdX opendbc/safety/tests/libsafety` and rerun.
- If you change the speed scale or a gas threshold, change `volvo.h`, `carstate.py` and
  `test_volvo.py` together. The self-consistency tests fail otherwise.
- New TX message: add it to `VOLVO_TX_MSGS` in `volvo.h` and to the `_TX_*_BUS_ADDRS` lists in the test.

## FlexRay box

With the FlexRay box, bus 1 is its CAN-FD link instead of the front_1 CAN, and gas, cruise and blinkers come from
forwarded FlexRay frames (`opendbc/dbc/volvo_flexray.dbc`). It is found by its heartbeat on the OBD pins while
fingerprinting, which sets `VolvoFlags.FLEXRAY_BOX` and `VOLVO_FLAG_FLEXRAY_BOX` (safetyParam 2, added to the CMA/SPA one).

- `FLEXRAY_RECORD_ONLY` in `values.py` (off) keeps openpilot from engaging with the box, in openpilot and in the panda
  (safetyParam 4). Use it on a car where gas and cruise may be laid out differently.
- openpilot also asks the box for all other FlexRay frames over the CAN-FD link, each in 1
  of 16 cycles (12.5 Hz). The box follows 64 entries, more frames take turns. The cycles change every few seconds, because a
  frame can carry other signals in other cycles. pandad logs them like the USB data below, plus bus 7 while the box is in
  bypass and doesn't know the side. openpilot logs the
  frame count, rate and losses in its `flexrayRecording` message, and shows problems on screen.
- With the box's USB port also connected to the comma, pandad logs all FlexRay data frames in the rlog: bus 5 = ECU side,
  bus 6 = vehicle side, address = frame ID, data = cycle count byte + payload. Payload bytes are one further than in
  `volvo_flexray.dbc` because of the cycle count.
- Blinkers are opt-in, with the `VolvoFlexrayBlinkers` setting (bit 8 of `alternativeExperience`): they turn on openpilot's
  lane changes, and there is no blind spot signal yet. The FlexRay frames are logged either way.
- Read only: the panda lets through the host heartbeat and SUBSCRIBE, no other box command and no FlexRay payload.
- No engaging without a fresh heartbeat (2.5 s), cruise frame and gas frame (250 ms). `volvo.h` and `carstate.py` must agree.
- pandad connects bus 1 to the OBD pins and enables CAN-FD (`flexray_box_link.h`), so the panda firmware needs no fork,
  but it has to be rebuilt and flashed with this `volvo.h`.
- The frame layouts were decoded on SPA cars. Check them on a CMA car before trusting them.
