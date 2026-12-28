# Native composite reserve and stiffness

The native manufacturing panel and core CLT routine use separate nominal T700 ply cards. The replay used the respective code inputs as documented below. These cards need independent material provenance before physical use.

The manufacturing routine reported a 1,000,000 reserve at 170 MPa transverse compression. Its material card gives 240 MPa compressive strength, so the first Tsai-Wu crossing under proportional load is 1.411764705882353. The old square-root rule ignored the linear stress term and used its reporting cap when the current index rounded to zero. At 40 MPa in tension, the actual reserve is 1.55 using the 62 MPa transverse tensile strength. The repaired routine returns both values, as well as 1.04347826087 at 230 MPa compression.

The general native CLT routine reported 18.297 GPa longitudinal modulus and 34.983 GPa shear modulus at 45° for one 0.15 mm ply. The independent work-conjugate compliance uses the native CLT material card of 135 GPa and 10 GPa normal moduli, 5.2 GPa shear modulus and 0.30 Poisson ratio. It gives 13.547 GPa longitudinal and 8.940 GPa shear modulus. The repair solves the full membrane and bending system for unit membrane loads and zero applied moments. It includes shear coupling and scales curvature by laminate thickness.

At the CLT card's 195 MPa transverse compressive strength, the native Hashin matrix index reported 1.31574394464. Restoring the linear compression term makes it one. The independently calculated 195 MPa ply stress and Tsai-Wu index remain at the expected values.

The Windows oracle executed three proportional-load cases, five ply angles and the compression-strength fixture. The linked core regression passed with the two changed production translation units rebuilt from `1a1e3b7` and the other library inputs verified against their previous build. The application build and platform packaging have separate gates. The model does not establish fatigue, damage progression, coupon strength or airworthiness. The homogenized nonlinear postprocessor and its separate damage evolution retain distinct verification requirements.

Receipts and the independent driver are under `.local/results/astra-f8-remaining/rc53-current/` in `native-composite-oracle.cpp`, `native-composite-before.log`, `native-clt-oracle.log` and `native-composite-after-identity.json`.
