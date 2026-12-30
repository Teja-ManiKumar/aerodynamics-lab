# Rounded-plate study portability

The [pressure lineage replay](ASTRA-F8-PRESSURE-LINEAGE-VALIDATION.md) preserved a four-study Windows project that reopened with three current records on Windows and none on Ubuntu WSL. Both builds computed the same engineering input digest. The two reconstructed meshes had 456 vertices, 912 triangles and identical connectivity, face IDs and solid IDs. Sixteen vertex positions differed. The largest separation was 1.86265 × 10⁻⁹ m. One differing ordinate came from rounding the same arc sine to adjacent single-precision values.

The rounded-plate builder now evaluates the trigonometry for the arc, straight-side subdivisions, bore and pattern rotation at double precision before converting to the existing single-precision mesh representation. The workbench still compares the actual analysis mesh against the mesh recorded by each study on open.

## Paired replay

| Check | Baseline | Repaired |
| --- | --- | --- |
| Original project reopened on Windows and Ubuntu WSL | The three current Windows studies appeared stale on WSL. | Both builds reconstructed the recorded mesh byte-for-byte. The three current studies and the older stale study retained their original statuses. |
| 552 rounded-plate configurations across lengths, widths, thicknesses, bore sizes and circular patterns | Mesh identities differed between Windows MinGW and Ubuntu WSL in 328 cases. | All analysis mesh identities matched across Windows MinGW, Windows MSVC and Ubuntu WSL. |
| Historical pressure attribution | Saved child and source IDs and digests were present. | Every restored evidence record matched the archived record. The Windows Results & Lineage panel showed the correct pressure source, structural convergence and the unrelated stale CFD study. |

Both builds saved a separate copy of the archived document and reopened it with the same four evidence records. Both report requests retained the exact CFD source occurrence and upstream result digest. The original project remains byte-identical on disk.

The matrix compares procedural mesh generation across Windows MinGW GCC 16.2, Windows MSVC 19.52 and Ubuntu WSL GCC 15.2. Eight of 552 configurations produced a different mesh identity from the earlier MinGW build. All eight used a 420 × 25 mm plate with an 8 mm bore radius, two thicknesses and four pattern counts. Saved studies whose mesh differs from the rebuilt mesh require a fresh solve to become current.

The full native CAD CTest passed on Windows MinGW in 286.54 seconds, on Windows MSVC in 234.91 seconds and on Ubuntu WSL in 950.87 seconds. The rebuilt desktop passed the offline render smoke test on both Windows builds. The contract, registry, master plan, scientific dossier and capability matrix checks passed.

N06 and F8-04 remain partial. This evidence covers the procedural rounded-plate mesh on the tested builds and the saved four-study project. More geometries, historical variants, export formats and platform coverage remain open. Recorded solver outcomes remain development evidence.

Verified source `10c136d146abb6ce7a3164d559990ec8d2ec3ab5`. The local archive `.local/results/astra-f8-remaining/ASTRA_EVIDENCE_10c136d_ROUNDED_PLATE_MESH_PORTABILITY.zip` contains 70 entries. Archive integrity and individual file digests passed. Archive SHA-256 `bdbf4271a2064e07be53202611f447ca8914707009e7feb23b99e6bd4676d1e0`.
