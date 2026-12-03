#include "lab/standard_library.hpp"

#include <algorithm>
#include <cctype>

namespace lab {

namespace {
std::string to_lower_copy(const std::string &s) {
    std::string out = s;
    for (char &ch : out) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return out;
}
} // namespace

const std::vector<std::string> &standard_library_categories() {
    static const std::vector<std::string> kCats = {
        "All",
        "Motors",
        "Turbines & EDFs",
        "Propellers",
        "Batteries & Tanks",
        "ESCs & Avionics",
        "Fasteners",
        "Bearings & Guides",
        "Tubes & Structures",
    };
    return kCats;
}

const std::vector<StandardPartSpec> &standard_library_catalog() {
    static const std::vector<StandardPartSpec> kCatalog = {
        {"motor_1103_8000kv", "Motors", "1103 8000KV Micro Brushless", StandardPartShape::MotorCan, 0.0038, 13.8, 1.5, 9.5, 13.8, 9.5, 8000.0, 2, 0.0, 0.025, 1.45, 55.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_1404_4600kv", "Motors", "1404 4600KV Ultralight", StandardPartShape::MotorCan, 0.0092, 18.2, 1.5, 12.2, 18.2, 12.2, 4600.0, 3, 0.0, 0.025, 3.8, 160.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_2207_1950kv", "Motors", "2207 1950KV Freestyle", StandardPartShape::MotorCan, 0.0325, 27.6, 5.0, 19.2, 27.6, 19.2, 1950.0, 6, 0.0, 0.025, 15.8, 880.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_ecoii_2807_1300kv", "Motors", "ECOII 2807 1300KV Long-Range", StandardPartShape::MotorCan, 0.0485, 33.9, 5.0, 21.5, 33.9, 21.5, 1300.0, 4, 0.0, 0.025, 21.2, 920.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_3115_900kv", "Motors", "3115 900KV Cinelifter", StandardPartShape::MotorCan, 0.114, 37.8, 5.0, 28.0, 37.8, 28.0, 900.0, 6, 0.0, 0.025, 38.5, 1560.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_mn3508_kv380", "Motors", "T-Motor MN3508 KV380", StandardPartShape::MotorCan, 0.103, 41.8, 4.0, 26.0, 41.8, 26.0, 380.0, 6, 0.0, 0.025, 24.5, 520.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"motor_mn501s_kv300", "Motors", "T-Motor MN501-S KV300", StandardPartShape::MotorCan, 0.165, 55.6, 6.0, 25.4, 55.6, 25.4, 300.0, 6, 0.0, 0.025, 41.0, 980.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_u8ii_kv100", "Motors", "T-Motor U8II Lite KV100", StandardPartShape::MotorCan, 0.242, 87.2, 8.0, 24.5, 87.2, 24.5, 100.0, 12, 0.0, 0.025, 76.0, 1850.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_p80iii_kv100", "Motors", "T-Motor P80III KV100", StandardPartShape::MotorCan, 0.63, 89.2, 12.0, 40.5, 89.2, 40.5, 100.0, 12, 0.0, 0.025, 174.0, 4600.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"motor_x11_coax_10kw", "Motors", "Heavy Agri X11+ Coaxial Unit", StandardPartShape::MotorCan, 1.68, 116.0, 16.0, 68.0, 116.0, 68.0, 78.0, 14, 0.0, 0.025, 310.0, 10200.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_coreless_7x20_1s", "Motors", "Micro Coreless 7x20mm Geared", StandardPartShape::MotorCan, 0.004, 7.0, 1.0, 20.0, 7.0, 20.0, 14500.0, 1, 0.0, 0.025, 0.34, 7.5, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_50mm_11b_4s", "Turbines & EDFs", "50mm 11-Blade 4S EDF", StandardPartShape::Turbine, 0.088, 52.0, 50.0, 64.0, 52.0, 64.0, 4300.0, 4, 0.0, 0.025, 8.9, 620.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_70mm_12b_6s", "Turbines & EDFs", "FMS 70mm 12-Blade 6S EDF", StandardPartShape::Turbine, 0.242, 72.0, 70.0, 98.0, 72.0, 98.0, 1850.0, 6, 0.0, 0.025, 21.58, 1510.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"edf_90mm_12b_8s", "Turbines & EDFs", "90mm 12-Blade 8S-12S EDF", StandardPartShape::Turbine, 0.56, 92.5, 90.0, 124.0, 92.5, 124.0, 1450.0, 8, 0.0, 0.025, 44.5, 3600.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_120mm_14s", "Turbines & EDFs", "120mm High-Thrust 14S EDF", StandardPartShape::Turbine, 1.18, 123.0, 120.0, 158.0, 123.0, 158.0, 690.0, 14, 0.0, 0.025, 94.0, 8200.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"turbine_kingtech_k45g4", "Turbines & EDFs", "KingTech K-45G4+ Micro Turbojet", StandardPartShape::Turbine, 0.45, 62.9, 40.0, 158.0, 62.9, 158.0, 0.0, 3, 0.0, 0.025, 44.15, 42000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"turbine_jetcat_p100rx", "Turbines & EDFs", "JetCat P100-RX Micro Turbojet", StandardPartShape::Turbine, 1.08, 97.0, 58.0, 243.0, 97.0, 243.0, 0.0, 3, 0.0, 0.025, 100.0, 96000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"turbine_jetcat_p220rxi", "Turbines & EDFs", "JetCat P220-RXi Turbojet", StandardPartShape::Turbine, 1.85, 116.8, 72.0, 298.0, 116.8, 298.0, 0.0, 3, 0.0, 0.025, 220.0, 210000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_3030x3", "Propellers", "3x3x3 Polycarbonate Tri-Blade", StandardPartShape::Propeller, 0.0018, 76.2, 5.0, 6.5, 76.2, 6.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 24.0, 3, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_51433x3", "Propellers", "5.1x4.3x3 FPV Freestyle Prop", StandardPartShape::Propeller, 0.0046, 129.5, 5.0, 8.0, 129.5, 8.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 21.0, 3, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_7040x2", "Propellers", "7x4x2 Glass-Nylon LR Prop", StandardPartShape::Propeller, 0.0078, 177.8, 5.0, 9.5, 177.8, 9.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 16.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_1045_mr", "Propellers", "10x4.5 MR Multirotor Prop", StandardPartShape::Propeller, 0.0135, 254.0, 6.0, 12.0, 254.0, 12.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 14.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_10x5_apce", "Propellers", "APC 10x5E Thin Electric", StandardPartShape::Propeller, 0.021, 254.0, 6.35, 13.0, 254.0, 13.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 15.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"prop_11x7_sport", "Propellers", "11x7E Fixed-Wing Pusher/Tractor", StandardPartShape::Propeller, 0.025, 279.4, 6.35, 14.0, 279.4, 14.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 19.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_15x5_cf", "Propellers", "T-Motor P15x5 Carbon Prop", StandardPartShape::Propeller, 0.021, 381.0, 4.0, 11.0, 381.0, 11.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 16.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"prop_18x61_cf", "Propellers", "18x6.1 Carbon Fiber Folding", StandardPartShape::Propeller, 0.036, 457.2, 6.0, 14.0, 457.2, 14.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 15.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_22x66_cf", "Propellers", "22x6.6 Heavy Lift CF", StandardPartShape::Propeller, 0.058, 558.8, 8.0, 16.0, 558.8, 16.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 14.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_30x105_cf", "Propellers", "T-Motor G30x10.5 CF", StandardPartShape::Propeller, 0.145, 762.0, 12.0, 22.0, 762.0, 22.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 15.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"prop_heli_750mm_blade", "Propellers", "750mm Symmetrical NACA0012 Heli Rotor", StandardPartShape::Propeller, 0.215, 1480.0, 10.0, 62.0, 1480.0, 62.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 10.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_crm_turbofan", "Propellers", "Wide-Chord Bypass Fan Rotor", StandardPartShape::Propeller, 0.34, 220.0, 24.0, 48.0, 220.0, 48.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 32.0, 12, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_1s_500mah", "Batteries & Tanks", "1S 500mAh LiHV Micro Pack", StandardPartShape::BatteryBox, 0.012, 58.0, 0.0, 58.0, 18.0, 7.5, 0.0, 1, 0.5, 0.065, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_3s_2200mah", "Batteries & Tanks", "3S 2200mAh 45C LiPo", StandardPartShape::BatteryBox, 0.188, 106.0, 0.0, 106.0, 35.0, 24.0, 0.0, 3, 2.2, 0.021, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_4s_4000_liion", "Batteries & Tanks", "4S 4000mAh Molicel P42A Li-Ion", StandardPartShape::BatteryBox, 0.282, 72.0, 0.0, 72.0, 44.0, 44.0, 0.0, 4, 4.0, 0.032, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_4s_4500_lipo", "Batteries & Tanks", "4S 4500mAh 50C LiPo", StandardPartShape::BatteryBox, 0.445, 138.0, 0.0, 138.0, 44.0, 36.0, 0.0, 4, 4.5, 0.018, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_6s_5000_60c", "Batteries & Tanks", "6S 5000mAh 60C EDF LiPo", StandardPartShape::BatteryBox, 0.78, 156.0, 0.0, 156.0, 48.0, 52.0, 0.0, 6, 5.0, 0.015, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_6s_10000_hv", "Batteries & Tanks", "6S 10000mAh Solid-State UAV", StandardPartShape::BatteryBox, 1.15, 168.0, 0.0, 168.0, 64.0, 54.0, 0.0, 6, 10.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"bat_6s_16000_lipo", "Batteries & Tanks", "6S 16000mAh Endurance LiPo", StandardPartShape::BatteryBox, 1.92, 192.0, 0.0, 192.0, 74.0, 68.0, 0.0, 6, 16.0, 0.014, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"bat_12s_22000_semi", "Batteries & Tanks", "12S 22000mAh Industrial Semi-Solid", StandardPartShape::BatteryBox, 5.35, 225.0, 0.0, 225.0, 148.0, 86.0, 0.0, 12, 22.0, 0.022, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"tank_jeta1_2500ml", "Batteries & Tanks", "Kevlar Jet-A1 Fuel Cell 2.5L", StandardPartShape::BatteryBox, 2.15, 210.0, 0.0, 210.0, 115.0, 110.0, 0.0, 3, 3.0, 0.02, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_15a_4in1", "ESCs & Avionics", "15A 2-4S 16x16mm 4-in-1 ESC", StandardPartShape::PcbModule, 0.0042, 24.0, 0.0, 24.0, 24.0, 5.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_35a_blheli32", "ESCs & Avionics", "35A 6S Single Arm BLHeli32 ESC", StandardPartShape::PcbModule, 0.0085, 32.0, 0.0, 32.0, 16.0, 6.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_60a_opto_6s", "ESCs & Avionics", "60A 6S Heavy Lift OPTO ESC", StandardPartShape::PcbModule, 0.044, 68.0, 0.0, 68.0, 28.0, 14.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_80a_12s_can", "ESCs & Avionics", "80A 12S Industrial FOC CAN ESC", StandardPartShape::PcbModule, 0.095, 78.0, 0.0, 78.0, 40.0, 18.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "DEVELOPMENT_BENCH_NOMINAL"},
        {"esc_160a_14s_hv", "ESCs & Avionics", "160A 14S High-Voltage OPTO ESC", StandardPartShape::PcbModule, 0.215, 96.0, 0.0, 96.0, 52.0, 24.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"fc_pixhawk_6x", "ESCs & Avionics", "Pixhawk 6X STM32H7 + Triple IMU", StandardPartShape::PcbModule, 0.073, 84.8, 0.0, 84.8, 44.0, 18.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "STANDARD_AUTOPILOT_NOMINAL"},
        {"fc_cube_orange_plus", "ESCs & Avionics", "CubePilot Cube Orange+ ADS-B", StandardPartShape::PcbModule, 0.075, 94.5, 0.0, 94.5, 44.3, 22.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "STANDARD_AUTOPILOT_NOMINAL"},
        {"gnss_rtk_dual", "ESCs & Avionics", "F9P Dual-Antenna RTK GNSS Module", StandardPartShape::PcbModule, 0.042, 54.0, 0.0, 54.0, 54.0, 16.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"lidar_livox_mid360", "ESCs & Avionics", "Solid-State 3D Dome LiDAR", StandardPartShape::MotorCan, 0.265, 65.0, 0.0, 60.0, 65.0, 60.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"pitot_ms4525do", "ESCs & Avionics", "MS4525DO Differential Airspeed Sensor", StandardPartShape::StructuralTube, 0.018, 8.0, 4.0, 85.0, 8.0, 85.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"servo_mg90s_micro", "ESCs & Avionics", "MG90S Metal-Gear 9g Servo", StandardPartShape::ServoBlock, 0.0134, 22.8, 0.0, 22.8, 12.2, 28.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.216, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"servo_bls177sv_hv", "ESCs & Avionics", "BLS177SV High-Torque Digital Servo", StandardPartShape::ServoBlock, 0.068, 40.5, 0.0, 40.5, 20.5, 37.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 3.63, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bolt_iso4762_m16", "Fasteners", "ISO 4762 M1.6x6 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.00014, 3.0, 1.6, 6.0, 3.0, 6.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 0, 940.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m2", "Fasteners", "ISO 4762 M2x8 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.000255, 3.98, 2.0, 8.0, 3.98, 8.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 0, 1490.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m25", "Fasteners", "ISO 4762 M2.5x10 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.000525, 4.68, 2.5, 10.0, 4.68, 10.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 1, 2440.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m3", "Fasteners", "ISO 4762 M3x12 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.001, 5.68, 3.0, 12.0, 5.68, 12.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 2, 3620.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m3_ti", "Fasteners", "ISO 4762 M3x12 Titanium Ti-6Al-4V", StandardPartShape::FastenerBolt, 0.00057, 5.68, 3.0, 12.0, 5.68, 12.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 2, 2867.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m4", "Fasteners", "ISO 4762 M4x16 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.0023, 7.22, 4.0, 16.0, 7.22, 16.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 3, 6320.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m5", "Fasteners", "ISO 4762 M5x20 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.004, 8.72, 5.0, 20.0, 8.72, 20.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 4, 10220.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m6", "Fasteners", "ISO 4762 M6x25 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.0076, 10.22, 6.0, 25.0, 10.22, 25.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 5, 14470.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m8", "Fasteners", "ISO 4762 M8x30 Socket Cap (12.9)", StandardPartShape::FastenerBolt, 0.0172, 13.27, 8.0, 30.0, 13.27, 30.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 5, 26350.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso4762_m10", "Fasteners", "ISO 4762 M10x35 Heavy Wing Bolt (12.9)", StandardPartShape::FastenerBolt, 0.032, 16.27, 10.0, 35.0, 16.27, 35.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 5, 41760.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"nut_iso4032_m3", "Fasteners", "ISO 7040 M3 Nyloc Hex Locknut", StandardPartShape::BallBearing, 0.00042, 5.5, 3.0, 4.0, 5.5, 4.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 2, 0.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"standoff_m3x25_alu", "Fasteners", "M3x25mm Anodized Alu 6061 Standoff", StandardPartShape::StructuralTube, 0.0009, 5.0, 3.0, 25.0, 5.0, 25.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_mr85zz", "Bearings & Guides", "DIN 625 MR85ZZ (5x8x2.5mm)", StandardPartShape::BallBearing, 0.0006, 8.0, 5.0, 2.5, 8.0, 2.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 218.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_mr105zz", "Bearings & Guides", "DIN 625 MR105ZZ (5x10x4mm)", StandardPartShape::BallBearing, 0.0013, 10.0, 5.0, 4.0, 10.0, 4.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 475.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6700zz", "Bearings & Guides", "DIN 625 6700ZZ Thin Section (10x15x4mm)", StandardPartShape::BallBearing, 0.0022, 15.0, 10.0, 4.0, 15.0, 4.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 855.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6800zz", "Bearings & Guides", "DIN 625 6800ZZ (10x19x5mm)", StandardPartShape::BallBearing, 0.0052, 19.0, 10.0, 5.0, 19.0, 5.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 1710.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6802zz", "Bearings & Guides", "DIN 625 6802ZZ (15x24x5mm)", StandardPartShape::BallBearing, 0.007, 24.0, 15.0, 5.0, 24.0, 5.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 2080.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6804zz", "Bearings & Guides", "DIN 625 6804ZZ Gimbal (20x32x7mm)", StandardPartShape::BallBearing, 0.018, 32.0, 20.0, 7.0, 32.0, 7.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 4020.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_608zz", "Bearings & Guides", "DIN 625 608ZZ Rotor Hub (8x22x7mm)", StandardPartShape::BallBearing, 0.012, 22.0, 8.0, 7.0, 22.0, 7.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 3350.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6900zz", "Bearings & Guides", "DIN 625 6900ZZ (10x22x6mm)", StandardPartShape::BallBearing, 0.0095, 22.0, 10.0, 6.0, 22.0, 6.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 2700.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6201_2rs", "Bearings & Guides", "DIN 625 6201-2RS High-Load (12x32x10mm)", StandardPartShape::BallBearing, 0.037, 32.0, 12.0, 10.0, 32.0, 10.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 6890.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"guide_lm8uu", "Bearings & Guides", "LM8UU Linear Ball Bushing (8x15x24mm)", StandardPartShape::BallBearing, 0.016, 15.0, 8.0, 24.0, 15.0, 24.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 265.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"tube_cf_8x6_300", "Tubes & Structures", "Carbon CF Tube OD 8x6mm x 300mm", StandardPartShape::StructuralTube, 0.0102, 8.0, 6.0, 300.0, 8.0, 300.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 18.4, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_12x10_350", "Tubes & Structures", "Carbon CF Tube OD 12x10mm x 350mm", StandardPartShape::StructuralTube, 0.0188, 12.0, 10.0, 350.0, 12.0, 350.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 66.2, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_16x14_400", "Tubes & Structures", "Carbon CF Boom OD 16x14mm x 400mm", StandardPartShape::StructuralTube, 0.0294, 16.0, 14.0, 400.0, 16.0, 400.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 163.5, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_20x18_450", "Tubes & Structures", "Carbon CF Boom OD 20x18mm x 450mm", StandardPartShape::StructuralTube, 0.0418, 20.0, 18.0, 450.0, 20.0, 450.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 328.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_25x22_500", "Tubes & Structures", "Carbon CF Arm OD 25x22mm x 500mm", StandardPartShape::StructuralTube, 0.0865, 25.0, 22.0, 500.0, 25.0, 500.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 945.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_30x27_600", "Tubes & Structures", "Carbon Heavy Spar OD 30x27mm x 600mm", StandardPartShape::StructuralTube, 0.125, 30.0, 27.0, 600.0, 30.0, 600.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 1680.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"extrusion_alu_2020_300", "Tubes & Structures", "Alu 6061-T6 2020 T-Slot Extrusion 300mm", StandardPartShape::BatteryBox, 0.135, 300.0, 0.0, 300.0, 20.0, 20.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 780.0, 0.0, "STANDARD_ISO_DIN"},
        {"spar_ti_7075_800", "Tubes & Structures", "7075-T6 Wing Carry-Through Box Spar 800mm", StandardPartShape::BatteryBox, 0.42, 800.0, 0.0, 800.0, 28.0, 22.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 4200.0, 0.0, "STANDARD_ISO_DIN"},
        {"motor_1806_2300kv", "Motors", "1806 2300KV Racing Brushless", StandardPartShape::MotorCan, 0.018, 23.0, 4.0, 15.0, 23.0, 15.0, 2300.0, 4, 0.0, 0.025, 7.4, 310.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_2306_1750kv", "Motors", "2306 1750KV Cinewhoop Brushless", StandardPartShape::MotorCan, 0.031, 28.5, 5.0, 18.5, 28.5, 18.5, 1750.0, 6, 0.0, 0.025, 14.9, 780.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_2814_900kv", "Motors", "2814 900KV Mapping Fixed-Wing", StandardPartShape::MotorCan, 0.098, 35.0, 5.0, 36.0, 35.0, 36.0, 900.0, 4, 0.0, 0.025, 24.0, 680.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_3520_650kv", "Motors", "3520 650KV Heavy Trainer", StandardPartShape::MotorCan, 0.195, 42.6, 6.0, 44.0, 42.6, 44.0, 650.0, 6, 0.0, 0.025, 46.5, 1650.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_4114_320kv", "Motors", "T-Motor MN4114 KV320 Endurance", StandardPartShape::MotorCan, 0.148, 46.2, 4.0, 26.0, 46.2, 26.0, 320.0, 6, 0.0, 0.025, 33.5, 720.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_5010_360kv", "Motors", "5010 360KV High-Torque Pancake", StandardPartShape::MotorCan, 0.088, 50.0, 4.0, 18.0, 50.0, 18.0, 360.0, 6, 0.0, 0.025, 26.5, 540.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_u10ii_kv100", "Motors", "T-Motor U10II KV100 12S Lift", StandardPartShape::MotorCan, 0.425, 87.0, 10.0, 35.0, 87.0, 35.0, 100.0, 12, 0.0, 0.025, 118.0, 3100.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_u13ii_kv100", "Motors", "T-Motor U13II KV100 14S Cargo", StandardPartShape::MotorCan, 0.945, 107.0, 15.0, 46.5, 107.0, 46.5, 100.0, 14, 0.0, 0.025, 245.0, 6800.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_u15xl_kv38", "Motors", "T-Motor U15XL 24S eVTOL Direct Drive", StandardPartShape::MotorCan, 3.45, 148.0, 22.0, 84.0, 148.0, 84.0, 38.0, 24, 0.0, 0.025, 680.0, 24000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_axial_emrax208", "Motors", "Axial-Flux EMRAX-208 Class 80kW HV", StandardPartShape::MotorCan, 9.4, 208.0, 25.0, 85.0, 208.0, 85.0, 18.0, 96, 0.0, 0.025, 1850.0, 80000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"motor_6374_190kv", "Motors", "6374 190KV Belt/Gear Drive Unit", StandardPartShape::MotorCan, 0.89, 63.0, 10.0, 74.0, 63.0, 74.0, 190.0, 10, 0.0, 0.025, 135.0, 3200.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_30mm_6b_2s", "Turbines & EDFs", "30mm 6-Blade 2S Micro EDF", StandardPartShape::Turbine, 0.022, 32.0, 30.0, 38.0, 32.0, 38.0, 7800.0, 2, 0.0, 0.025, 2.4, 110.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_64mm_12b_4s", "Turbines & EDFs", "64mm 12-Blade 4S Sport EDF", StandardPartShape::Turbine, 0.165, 66.5, 64.0, 84.0, 66.5, 84.0, 2800.0, 4, 0.0, 0.025, 14.5, 960.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_80mm_12b_6s", "Turbines & EDFs", "FMS 80mm Pro 12-Blade 6S EDF", StandardPartShape::Turbine, 0.345, 82.5, 80.0, 112.0, 82.5, 112.0, 2000.0, 6, 0.0, 0.025, 32.0, 2400.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"edf_105mm_12s", "Turbines & EDFs", "105mm Machined CNC 12S EDF", StandardPartShape::Turbine, 0.78, 108.0, 105.0, 142.0, 108.0, 142.0, 880.0, 12, 0.0, 0.025, 68.0, 5400.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"turbine_k70g4", "Turbines & EDFs", "KingTech K-70G4+ 7kg Micro Turbojet", StandardPartShape::Turbine, 0.78, 77.6, 48.0, 195.0, 77.6, 195.0, 0.0, 3, 0.0, 0.025, 68.6, 66000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"turbine_p160rxi", "Turbines & EDFs", "JetCat P160-RXi-B 160N Turbojet", StandardPartShape::Turbine, 1.62, 112.0, 68.0, 292.0, 112.0, 292.0, 0.0, 3, 0.0, 0.025, 160.0, 152000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"turbine_p300pro", "Turbines & EDFs", "JetCat P300-PRO 300N Heavy UAV Jet", StandardPartShape::Turbine, 2.48, 132.0, 82.0, 355.0, 132.0, 355.0, 0.0, 3, 0.0, 0.025, 300.0, 290000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"turboprop_tp100", "Turbines & EDFs", "PBS TP100 Class 180kW UAV Turboprop", StandardPartShape::Turbine, 61.6, 330.0, 180.0, 890.0, 330.0, 890.0, 0.0, 6, 0.0, 0.025, 2400.0, 180000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"rocket_solid_l1000", "Turbines & EDFs", "54mm Composite Solid Booster 1kNs", StandardPartShape::Turbine, 0.92, 54.0, 16.0, 325.0, 54.0, 325.0, 0.0, 0, 0.0, 0.025, 420.0, 180000.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_4025x2", "Propellers", "4x2.5x2 Ultralight Bi-Blade", StandardPartShape::Propeller, 0.0024, 101.6, 5.0, 7.0, 101.6, 7.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 18.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_6040x2", "Propellers", "6x4E Glass-Filled Tractor Prop", StandardPartShape::Propeller, 0.0062, 152.4, 5.0, 9.0, 152.4, 9.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 20.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_8045_mr", "Propellers", "8x4.5 MR Multirotor Prop", StandardPartShape::Propeller, 0.0095, 203.2, 6.0, 11.0, 203.2, 11.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 16.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_9450_selflock", "Propellers", "9450 Quick-Lock Composite Prop", StandardPartShape::Propeller, 0.0115, 238.8, 8.0, 11.5, 238.8, 11.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 14.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_12x6_apce", "Propellers", "APC 12x6E Thin Electric", StandardPartShape::Propeller, 0.029, 304.8, 6.35, 15.0, 304.8, 15.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 16.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_13x45_cf", "Propellers", "13x4.5 Carbon High-Efficiency MR", StandardPartShape::Propeller, 0.017, 330.2, 4.0, 10.5, 330.2, 10.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 13.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_14x8_fold", "Propellers", "14x8 Carbon Glider Folding Blade Pair", StandardPartShape::Propeller, 0.028, 355.6, 8.0, 16.0, 355.6, 16.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 20.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_16x54_cf", "Propellers", "16x5.4 Carbon VTOL Transition", StandardPartShape::Propeller, 0.0265, 406.4, 4.0, 12.0, 406.4, 12.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 15.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_24x8_cf", "Propellers", "24x8.0 Cargo Octo Carbon", StandardPartShape::Propeller, 0.072, 609.6, 8.0, 18.0, 609.6, 18.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 15.5, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_36x12_evtol", "Propellers", "36x12 Low-Noise Swept Tip Rotor", StandardPartShape::Propeller, 0.24, 914.4, 12.0, 28.0, 914.4, 28.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 14.5, 3, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_toroidal_1050", "Propellers", "10x5 Toroidal Closed-Loop Quiet Prop", StandardPartShape::Propeller, 0.0225, 254.0, 6.0, 18.0, 254.0, 18.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 15.0, 2, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"prop_scimitar_20x10_3b", "Propellers", "20x10 3-Blade Scimitar Turboprop", StandardPartShape::Propeller, 0.118, 508.0, 10.0, 24.0, 508.0, 24.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 22.0, 3, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_2s_850mah", "Batteries & Tanks", "2S 850mAh 75C Micro LiPo", StandardPartShape::BatteryBox, 0.048, 64.0, 0.0, 64.0, 30.0, 15.0, 0.0, 2, 0.85, 0.038, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_3s_1500mah", "Batteries & Tanks", "3S 1500mAh 95C Race LiPo", StandardPartShape::BatteryBox, 0.132, 76.0, 0.0, 76.0, 35.0, 22.0, 0.0, 3, 1.5, 0.019, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_4s_1550_race", "Batteries & Tanks", "4S 1550mAh 120C Freestyle LiPo", StandardPartShape::BatteryBox, 0.184, 77.0, 0.0, 77.0, 36.0, 30.0, 0.0, 4, 1.55, 0.015, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_6s_1300_hv", "Batteries & Tanks", "6S 1300mAh 130C FPV LiHV", StandardPartShape::BatteryBox, 0.228, 78.0, 0.0, 78.0, 38.0, 39.0, 0.0, 6, 1.3, 0.018, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_6s_8000_liion", "Batteries & Tanks", "6S2P 8000mAh Molicel Endurance", StandardPartShape::BatteryBox, 0.865, 144.0, 0.0, 144.0, 64.0, 46.0, 0.0, 6, 8.0, 0.024, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_8s_12000_solid", "Batteries & Tanks", "8S 12000mAh Semi-Solid 300Wh/kg", StandardPartShape::BatteryBox, 1.48, 174.0, 0.0, 174.0, 72.0, 58.0, 0.0, 8, 12.0, 0.02, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_12s_16000_smart", "Batteries & Tanks", "12S 16000mAh CAN-BMS Smart Pack", StandardPartShape::BatteryBox, 4.1, 212.0, 0.0, 212.0, 136.0, 78.0, 0.0, 12, 16.0, 0.017, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bat_14s_28000_agri", "Batteries & Tanks", "14S 28000mAh Agri Heavy-Lift Pack", StandardPartShape::BatteryBox, 7.65, 265.0, 0.0, 265.0, 168.0, 102.0, 0.0, 14, 28.0, 0.016, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"tank_h2_lh2_6l", "Batteries & Tanks", "Cryo-Composite 350bar H2 Cylinder 6L", StandardPartShape::StructuralTube, 2.95, 176.0, 158.0, 385.0, 176.0, 385.0, 0.0, 12, 45.0, 0.035, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"tank_jeta1_10l_bladder", "Batteries & Tanks", "MIL-T-27422 10L Crash-Res Bladder", StandardPartShape::BatteryBox, 8.4, 320.0, 0.0, 320.0, 210.0, 185.0, 0.0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_45a_4in1", "ESCs & Avionics", "45A 6S 30.5x30.5mm 4-in-1 BLHeli32", StandardPartShape::PcbModule, 0.0145, 41.0, 0.0, 41.0, 38.0, 7.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_120a_12s_foc", "ESCs & Avionics", "120A 12S Sealed Waterproof FOC ESC", StandardPartShape::PcbModule, 0.145, 86.0, 0.0, 86.0, 46.0, 22.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"esc_250a_hv_siC", "ESCs & Avionics", "250A 24S SiC MOSFET Inverter", StandardPartShape::PcbModule, 0.48, 135.0, 0.0, 135.0, 92.0, 34.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"fc_holybro_kakute_h7", "ESCs & Avionics", "Kakute H743 Dual-Gyro Flight Stack", StandardPartShape::PcbModule, 0.011, 35.0, 0.0, 35.0, 35.0, 8.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "STANDARD_AUTOPILOT_NOMINAL"},
        {"imu_industrial_adis16470", "ESCs & Avionics", "ADIS16470 Tactical 6-DoF MEMS IMU", StandardPartShape::PcbModule, 0.012, 28.0, 0.0, 28.0, 24.0, 12.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "STANDARD_AUTOPILOT_NOMINAL"},
        {"mag_rm3100_pni", "ESCs & Avionics", "PNI RM3100 Geomagnetic 3-Axis Mag", StandardPartShape::PcbModule, 0.0045, 22.0, 0.0, 22.0, 22.0, 4.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "STANDARD_AUTOPILOT_NOMINAL"},
        {"optflow_pmw3901_tof", "ESCs & Avionics", "PMW3901 Optical Flow + VL53L1X Range", StandardPartShape::PcbModule, 0.0038, 20.0, 0.0, 20.0, 16.0, 5.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"telem_900mhz_sik", "ESCs & Avionics", "RFD900x Long-Range Telemetry Modem", StandardPartShape::PcbModule, 0.0145, 57.0, 0.0, 57.0, 30.0, 12.8, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"transponder_adsb_uavionix", "ESCs & Avionics", "Ping200X Mode-S ADS-B Transponder", StandardPartShape::PcbModule, 0.05, 64.0, 0.0, 64.0, 58.0, 15.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"cam_eo_ir_gimbal", "ESCs & Avionics", "3-Axis 30x EO + 640p LWIR Gimbal Pod", StandardPartShape::MotorCan, 0.385, 88.0, 0.0, 106.0, 88.0, 106.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 0.0, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"servo_kstd_x10_wing", "ESCs & Avionics", "KST X10 Thin-Wing 10mm Metal HV Servo", StandardPartShape::ServoBlock, 0.028, 30.0, 0.0, 30.0, 10.0, 35.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 1.06, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"servo_volz_da26_can", "ESCs & Avionics", "Industrial Redundant CAN-Bus Wing Actuator", StandardPartShape::ServoBlock, 0.145, 52.0, 0.0, 52.0, 26.0, 44.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 0.0, 6.4, "MANUFACTURER_NOMINAL_UNVERIFIED_ESTIMATE"},
        {"bolt_an3_10_cad", "Fasteners", "AN3-10A Cad-Plated 10-32 Shear Bolt", StandardPartShape::FastenerBolt, 0.0052, 9.52, 4.82, 27.0, 9.52, 27.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 4, 9450.0, 0.0, 0.0, 0.0, "STANDARD_AN_MS_NAS"},
        {"bolt_an4_12_cad", "Fasteners", "AN4-12A Structural Wing-Root Bolt", StandardPartShape::FastenerBolt, 0.0114, 11.11, 6.35, 33.3, 11.11, 33.3, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 5, 16400.0, 0.0, 0.0, 0.0, "STANDARD_AN_MS_NAS"},
        {"bolt_nas1351_m4_ss", "Fasteners", "NAS1351-4H16 A286 CRES Socket Cap", StandardPartShape::FastenerBolt, 0.0024, 7.0, 4.0, 16.0, 7.0, 16.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 3, 5850.0, 0.0, 0.0, 0.0, "STANDARD_AN_MS_NAS"},
        {"bolt_iso7380_m3_btn", "Fasteners", "ISO 7380 M3x10 Button-Head Fairing Screw", StandardPartShape::FastenerBolt, 0.00072, 5.7, 3.0, 10.0, 5.7, 10.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 2, 2950.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso10642_m4_csk", "Fasteners", "ISO 10642 M4x12 Flush Countersunk (10.9)", StandardPartShape::FastenerBolt, 0.00145, 8.0, 4.0, 12.0, 8.0, 12.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 3, 5200.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bolt_iso10642_m5_csk", "Fasteners", "ISO 10642 M5x16 Flush Skin Countersunk", StandardPartShape::FastenerBolt, 0.0028, 10.0, 5.0, 16.0, 10.0, 16.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 4, 8300.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"rivet_ms20470ad4", "Fasteners", "MS20470AD4-6 Solid 2117-T4 Alum Rivet", StandardPartShape::FastenerBolt, 0.00048, 6.35, 3.17, 9.5, 6.35, 9.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 2, 1720.0, 0.0, 0.0, 0.0, "STANDARD_AN_MS_NAS"},
        {"rivet_cherrymax_cr3213", "Fasteners", "CR3213-4-03 CherryMAX Structural Blind Rivet", StandardPartShape::FastenerBolt, 0.00068, 6.4, 3.17, 10.0, 6.4, 10.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 2, 2480.0, 0.0, 0.0, 0.0, "STANDARD_AN_MS_NAS"},
        {"nut_ms21042_l3", "Fasteners", "MS21042-L3 Jet-Nut Self-Locking 10-32", StandardPartShape::BallBearing, 0.0016, 8.2, 4.82, 5.5, 8.2, 5.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 4, 0.0, 0.0, 0.0, 0.0, "STANDARD_AN_MS_NAS"},
        {"insert_helicoil_m4", "Fasteners", "DIN 8140 M4x1.5D 304SS Wire Thread Insert", StandardPartShape::BallBearing, 0.00035, 5.1, 4.0, 6.0, 5.1, 6.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 3, 0.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"pin_iso2338_4m6x20", "Fasteners", "ISO 2338 4m6x20 Hardened Steel Dowel Pin", StandardPartShape::StructuralTube, 0.00198, 4.0, 0.0, 20.0, 4.0, 20.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 3, 7800.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"washer_din125_m5", "Fasteners", "DIN 125A M5 Hardened Structural Washer", StandardPartShape::BallBearing, 0.00052, 10.0, 5.3, 1.0, 10.0, 1.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, 4, 0.0, 0.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_mr63zz", "Bearings & Guides", "DIN 625 MR63ZZ Micro Gimbal (3x6x2.5mm)", StandardPartShape::BallBearing, 0.00032, 6.0, 3.0, 2.5, 6.0, 2.5, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 148.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_625zz", "Bearings & Guides", "DIN 625 625ZZ Control Bellcrank (5x16x5mm)", StandardPartShape::BallBearing, 0.0049, 16.0, 5.0, 5.0, 16.0, 5.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 1730.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_6806_2rs", "Bearings & Guides", "DIN 625 6806-2RS Hub (30x42x7mm)", StandardPartShape::BallBearing, 0.026, 42.0, 30.0, 7.0, 42.0, 7.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 4500.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_7001ac_ang", "Bearings & Guides", "DIN 628 7001AC Angular-Contact Thrust (12x28x8mm)", StandardPartShape::BallBearing, 0.021, 28.0, 12.0, 8.0, 28.0, 8.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 5850.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_7202_hybrid", "Bearings & Guides", "Si3N4 Ceramic Hybrid High-RPM 7202 (15x35x11mm)", StandardPartShape::BallBearing, 0.036, 35.0, 15.0, 11.0, 35.0, 11.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 8800.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_rodend_phs6", "Bearings & Guides", "DIN ISO 12240 PHS6 Spherical Control Rod-End", StandardPartShape::BallBearing, 0.029, 20.0, 6.0, 9.0, 20.0, 9.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 4300.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_thrust_f8_16m", "Bearings & Guides", "DIN 711 F8-16M Axial Rotor Blade Thrust", StandardPartShape::BallBearing, 0.008, 16.0, 8.0, 5.0, 16.0, 5.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 2500.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bearing_needle_hk1010", "Bearings & Guides", "DIN 618 HK1010 Drawn-Cup Needle (10x14x10mm)", StandardPartShape::BallBearing, 0.0046, 14.0, 10.0, 10.0, 14.0, 10.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 4250.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"guide_lm12uu", "Bearings & Guides", "LM12UU Linear Retract Bushing (12x21x30mm)", StandardPartShape::BallBearing, 0.0315, 21.0, 12.0, 30.0, 21.0, 30.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 510.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"bushing_iglidur_g_8mm", "Bearings & Guides", "Self-Lubricating Flanged Flap Bushing 8x10x8", StandardPartShape::BallBearing, 0.0012, 10.0, 8.0, 8.0, 10.0, 8.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 1800.0, 0.0, 0.0, "STANDARD_ISO_DIN"},
        {"tube_cf_4x2_500", "Tubes & Structures", "Pultruded Carbon Rod OD 4x2mm x 500mm", StandardPartShape::StructuralTube, 0.0075, 4.0, 2.0, 500.0, 4.0, 500.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 1.38, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_10x8_400", "Tubes & Structures", "Carbon Roll-Wrapped Tube OD 10x8mm x 400mm", StandardPartShape::StructuralTube, 0.0175, 10.0, 8.0, 400.0, 10.0, 400.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 37.8, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_14x12_450", "Tubes & Structures", "Carbon Roll-Wrapped Tube OD 14x12mm x 450mm", StandardPartShape::StructuralTube, 0.0285, 14.0, 12.0, 450.0, 14.0, 450.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 108.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_18x16_500", "Tubes & Structures", "Carbon Boom OD 18x16mm x 500mm", StandardPartShape::StructuralTube, 0.042, 18.0, 16.0, 500.0, 18.0, 500.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 236.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_35x31_700", "Tubes & Structures", "Carbon eVTOL Boom OD 35x31mm x 700mm", StandardPartShape::StructuralTube, 0.228, 35.0, 31.0, 700.0, 35.0, 700.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 3240.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_cf_45x40_900", "Tubes & Structures", "Heavy Wing D-Spar Tube OD 45x40mm x 900mm", StandardPartShape::StructuralTube, 0.475, 45.0, 40.0, 900.0, 45.0, 900.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 9650.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"tube_ti_gr5_12x10_300", "Tubes & Structures", "Ti-6Al-4V Landing Gear Strut 12x10mm x 300mm", StandardPartShape::StructuralTube, 0.046, 12.0, 10.0, 300.0, 12.0, 300.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 58.0, 0.0, "STANDARD_ISO_DIN"},
        {"tube_al_6061_16x13_400", "Tubes & Structures", "Al 6061-T6 Seamless Boom 16x13mm x 400mm", StandardPartShape::StructuralTube, 0.074, 16.0, 13.0, 400.0, 16.0, 400.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 125.0, 0.0, "STANDARD_ISO_DIN"},
        {"plate_g10_fr4_150x100", "Tubes & Structures", "FR4 / G10 Avionics Carrier Plate 2mm", StandardPartShape::BatteryBox, 0.0555, 150.0, 0.0, 150.0, 100.0, 2.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 1.6, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"plate_cf_3k_200x150", "Tubes & Structures", "3K Twill CF Bulkhead Plate 200x150x3mm", StandardPartShape::BatteryBox, 0.142, 200.0, 0.0, 200.0, 150.0, 3.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 29.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"honeycomb_nomex_300x200", "Tubes & Structures", "Nomex HRH-10 Sandwich Rib Panel 10mm", StandardPartShape::BatteryBox, 0.088, 300.0, 0.0, 300.0, 200.0, 10.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 115.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"spar_cf_ibeam_1000", "Tubes & Structures", "T700S Prepreg I-Beam Main Spar 1000mm", StandardPartShape::BatteryBox, 0.365, 1000.0, 0.0, 1000.0, 24.0, 34.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 6850.0, 0.0, "STANDARD_COMPOSITE_NOMINAL"},
        {"strut_aerofoil_al7075", "Tubes & Structures", "Streamlined 7075-T6 Wing Strut 650mm", StandardPartShape::StructuralTube, 0.245, 28.0, 22.0, 650.0, 28.0, 650.0, 0.0, 0, 0.0, 0.025, 0.0, 0.0, 0.0, 0, -1, 0.0, 0.0, 590.0, 0.0, "STANDARD_ISO_DIN"}
    };
    return kCatalog;
}

std::vector<const StandardPartSpec *> search_standard_library(const std::string &category, const std::string &query) {
    const std::string cat_l = to_lower_copy(category);
    const std::string q_l = to_lower_copy(query);
    std::vector<const StandardPartSpec *> out;
    for (const auto &item : standard_library_catalog()) {
        if (!cat_l.empty() && cat_l != "all" && to_lower_copy(item.category) != cat_l) continue;
        if (!q_l.empty() && to_lower_copy(item.name).find(q_l) == std::string::npos &&
            to_lower_copy(item.id).find(q_l) == std::string::npos) {
            continue;
        }
        out.push_back(&item);
    }
    return out;
}

const StandardPartSpec *find_standard_part_by_id(const std::string &id) {
    for (const auto &item : standard_library_catalog()) {
        if (item.id == id) return &item;
    }
    return nullptr;
}

} // namespace lab
