# nRF52840 battery calibration

D336 stores `set adc.multiplier N` as a voltage-divider ratio. The same
numeric argument in some upstream MeshCore and older
ommesh-fw releases is instead the number of millivolts per ADC count.
Do not paste a value from another firmware without confirming its unit.

- `set adc.multiplier.lsb N`: use a known millivolts-per-count value on
  nRF52840. The value is persisted with the unit in a separate key.
- `set adc.multiplier N`: keep the D336 divider-ratio convention.
- `get adc.multiplier.unit`: show `mV/LSB`, `divider` or `default`.
- `set adc.multiplier 0`: use the board's default calibration.

An unmarked native value is left alone for compatibility with existing
settings. If its origin is unknown, use the board default and compare
the reported voltage with a meter before applying a custom calibration.
An older firmware that does not read the new key uses the board default
after downgrade; verify voltage again.
