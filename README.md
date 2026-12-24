# sc2-powertrain

> **Repository origin:** This Car 2.5 repository was created from the [`v2.0.00`](https://github.com/badgerloop-software/sc2-powertrain/tree/v2.0.00) tag of the original [`badgerloop-software/sc2-powertrain`](https://github.com/badgerloop-software/sc2-powertrain) repository. The starting commit is `ba6d4b7`.

## TODO

- [ ] Read the saved BPS fault at startup. It is ignored today, so a restart turns the battery back on. Fix together with the clear command below, or a fault can never be cleared.
- [ ] Make the fault clear command (`0x7EB`) stick. `fault_detected` stays true, so `updateBatteryEnable()` saves the fault again within 50 ms.
- [ ] Port the fault tests in `test/` to Zephyr. They still expect the Arduino version and do not build.
