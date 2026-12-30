# Custom control graph host verification

The baseline C99 preview assigned zero to every input outside its conventional named excitation cases. A graph with a custom input and a finite gain of `DBL_MAX` passed the host software-in-the-loop check. A two-unit input makes that test graph's output nonfinite. The regression on the baseline failed because the graph reported a valid preview.

The verifier now starts custom channels at their authored values, pulses each channel independently, and then uses a signed multilevel sequence. It preserves the named pitch-reference, airspeed and enable scenarios. A host pass requires observed variation on every declared input. The report shows the varied and declared input counts. The overflow regression now refuses the graph at the second host sample before export. These synthetic input vectors measure host compiler behavior. Input variation alone gives no assurance that every branch, internal state or operational regime was exercised.

## Desktop export and independent response

Computer Use opened a saved trainer containing two custom inputs, a subtracting summation and a 20 Hz biquad notch with Q = 2. The production control editor's C99 preview ran the generated C over 260 samples at 200 Hz. It reported `HOST_C99_OUTPUT_MATCH`, zero difference from the built-in evaluator and `inputs varied=2/2`. The export completed. The GUI and headless C and header bytes matched.

The exported C was independently built by the local GCC host compiler and compared against SciPy direct-form filtering of the documented notch transfer function. Four 2,000-sample cases exercised separate positive and negative input impulse paths, the notch center tone and a mixture of passband and stopband tones across both inputs. All 8,000 samples agreed with the reference. The largest absolute difference was 9.99 × 10⁻¹⁶. The steady 20 Hz output RMS was below 10⁻¹² in the numerical fixture.

The native CAD and engineering core pro targets passed together in 105.50 seconds. An independent rebuild and 16-target CTest run passed. These runs cover 17 distinct Windows native test targets. The long MMS suite was rebuilt and was outside this replay. Desktop smoke and the five repository consistency checks passed.

A33 remains partial. The exported PX4 and STM32 files are host adapter examples. Target runtime, actual hardware interfaces, independent MISRA-C review and MC/DC evidence remain open.

Verified source `94d12415f90105e6cdd6bceddc5b66dd7f6b2d8b`, baseline `13cd2f15a24d0b495b1093b850ebbd8142ee4d79`. Local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_94d1241_CONTROL_HOST_STIMULUS.zip` contains 28 entries. SHA-256 `46e51114031b5d9643612122aeae72300130baa16c8ecf646f3a5d6398bbe40d`. ZIP integrity and every entry hash passed.
