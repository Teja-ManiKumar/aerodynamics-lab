"""Download and SHA-256 verify optional external public research flight datasets into data/local/."""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import urllib.request

ROOT = Path(__file__).resolve().parents[1]

OPEN_PACKS = {
    "cmu_m100_flights_csv": {
        "title": "CMU AirLab Matrice 100 209-Flight Telemetry CSV (107 MB, CC BY 4.0)",
        "url": "https://ndownloader.figshare.com/files/24020030",
        "dest": "data/local/external_packs/cmu_m100_2021/flights.csv",
        "license": "CC-BY-4.0",
    },
    "tzi4_joined_samples": {
        "title": "tzi4 Multicopter ArduPilot 30,782-Sample Joined Validation CSV.GZ (1.3 MB, MIT)",
        "url": "https://raw.githubusercontent.com/tzi4/Multicopter_Battery_and_Range_Calculations/main/data/validation/2026-07-21/joined-samples.csv.gz",
        "dest": "data/local/external_packs/tzi4_multicopter_2026/joined-samples.csv.gz",
        "expected_sha256": "1dd0a70134eb52e227449cbe5c2ce6d4ed74aaddbe4abd811e5e43bd5410e3b9",
        "license": "MIT",
    },
    "idf_ds_fixedwing_speedybee": {
        "title": "IDF-DS Fixed-Wing UAS Flight Telemetry Pack — Speedybee (580 MB, Zenodo 16992976)",
        "url": "https://zenodo.org/api/records/16992976/files/Speedybee%20DataSet.zip/content",
        "dest": "data/local/external_packs/idf_ds_16992976/Speedybee_DataSet.zip",
        "license": "Zenodo Open Access (review publisher terms)",
    },
    "enodise_config_c_coaxial_vki": {
        "title": "H2020 ENODISE Config C VKI Single & Contra-Rotating/Coaxial Propeller Wind Tunnel (CC BY 4.0, Zenodo 8334930)",
        "url": "https://zenodo.org/records/8334930/files/Dataset_ENODISE_Experimental_Campaign_Config_C.zip?download=1",
        "dest": "data/local/external_packs/enodise_8334930/Config_C_Coaxial.zip",
        "license": "CC-BY-4.0",
    },
    "enodise_config_b2_prop_wing_ecl": {
        "title": "H2020 ENODISE Config B2 ECL Prop-on-Wing Distributed Propulsion Wind Tunnel (CC BY 4.0, Zenodo 7925336)",
        "url": "https://zenodo.org/records/7925336/files/Data_ENODISE_config_B2_ECL.zip?download=1",
        "dest": "data/local/external_packs/enodise_7925336/Config_B2_PropWing.zip",
        "license": "CC-BY-4.0",
    },
    "enodise_config_b3_vtol_tud_nlr": {
        "title": "H2020 ENODISE Config B3 TUD/NLR Side-by-Side VTOL Wake PIV/PTV (CC BY 4.0, Zenodo 8283630)",
        "url": "https://zenodo.org/records/8283630/files/B3-VTOL.zip?download=1",
        "dest": "data/local/external_packs/enodise_8283630/B3-VTOL.zip",
        "license": "CC-BY-4.0",
    },
    "zenodo_liion_const_power_5196334": {
        "title": "Li-Ion Constant-Power 330W-3300W Charge/Discharge Telemetry CSV (2.9 MB, CC BY 4.0, Zenodo 5196334)",
        "url": "https://zenodo.org/records/5196334/files/Lithium_Ion_Battery_Testing_Data.csv?download=1",
        "dest": "data/local/external_packs/zenodo_5196334/Lithium_Ion_Battery_Testing_Data.csv",
        "license": "CC-BY-4.0",
    },
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="List available open flight datasets")
    parser.add_argument("--pack", choices=sorted(OPEN_PACKS), help="Download and verify a specific dataset pack into data/local/")
    args = parser.parse_args()

    if args.list or not args.pack:
        print(json.dumps(OPEN_PACKS, indent=2))
        return 0

    meta = OPEN_PACKS[args.pack]
    dest = ROOT / meta["dest"]
    dest.parent.mkdir(parents=True, exist_ok=True)
    req = urllib.request.Request(meta["url"], headers={"User-Agent": "AerodynamicsLab/1.0"})
    data = urllib.request.urlopen(req, timeout=120).read()
    digest = sha256(data).hexdigest()
    expected = meta.get("expected_sha256")
    if expected and digest != expected:
        raise SystemExit(f"SHA-256 mismatch for {args.pack}: got {digest}, expected {expected}")
    dest.write_bytes(data)
    print(json.dumps({"pack": args.pack, "dest": str(dest), "bytes": len(data), "sha256": digest, "status": "DEVELOPMENT_LOCAL_PACK"}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
